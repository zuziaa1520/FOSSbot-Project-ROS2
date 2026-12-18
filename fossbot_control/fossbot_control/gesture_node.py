"""Hand gesture control for the FOSSBot, using MediaPipe hand landmarks.

    peace sign (index + middle finger up)  -> spin left
    shaka      (thumb + little finger out) -> spin right
    anything else / no hand                -> stop

The node reads frames from a webcam (or a stream URL), finds the hand with the
MediaPipe Hand Landmarker, classifies the gesture from the 21 landmarks and
publishes a Twist on /cmd_vel and the gesture name on /gesture.

    ros2 run fossbot_control gesture_node
    ros2 run fossbot_control gesture_node --ros-args \
        -p camera_source:=http://localhost:8080/video
"""
import math
import os
import time

from ament_index_python.packages import get_package_share_directory
from ament_index_python.packages import PackageNotFoundError
import cv2
from geometry_msgs.msg import Twist
import mediapipe as mp
from mediapipe.tasks.python import BaseOptions
from mediapipe.tasks.python import vision
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from std_msgs.msg import String

WINDOW_NAME = 'FOSSBot gesture control'

GESTURE_NONE = 'none'
GESTURE_PEACE = 'peace'
GESTURE_SHAKA = 'shaka'

# Indices of the MediaPipe hand landmarks used below
WRIST = 0
THUMB_IP, THUMB_TIP = 3, 4
INDEX_MCP, INDEX_PIP, INDEX_TIP = 5, 6, 8
MIDDLE_MCP, MIDDLE_PIP, MIDDLE_TIP = 9, 10, 12
RING_PIP, RING_TIP = 14, 16
PINKY_MCP, PINKY_PIP, PINKY_TIP = 17, 18, 20

# Pairs of landmarks to draw the hand skeleton in the preview window
HAND_CONNECTIONS = [
    (0, 1), (1, 2), (2, 3), (3, 4),
    (0, 5), (5, 6), (6, 7), (7, 8),
    (5, 9), (9, 10), (10, 11), (11, 12),
    (9, 13), (13, 14), (14, 15), (15, 16),
    (13, 17), (0, 17), (17, 18), (18, 19), (19, 20),
]


def distance(a, b):
    """2D distance between two normalised landmarks."""
    return math.hypot(a.x - b.x, a.y - b.y)


def finger_extended(landmarks, pip, tip, ratio=1.2):
    """Check if a finger is straight.

    A finger is straight if its tip is clearly further from the wrist than
    its middle joint (PIP). This works for any rotation of the hand.
    """
    wrist = landmarks[WRIST]
    return distance(wrist, landmarks[tip]) > ratio * distance(
        wrist, landmarks[pip])


def thumb_extended(landmarks):
    """Check if the thumb sticks out.

    The thumb is out if its tip is far from the index knuckle and further
    from the little finger knuckle than its own middle joint.
    """
    palm_size = distance(landmarks[WRIST], landmarks[MIDDLE_MCP])
    away_from_index = distance(
        landmarks[THUMB_TIP], landmarks[INDEX_MCP]) > 0.6 * palm_size
    away_from_palm = distance(
        landmarks[THUMB_TIP], landmarks[PINKY_MCP]) > distance(
        landmarks[THUMB_IP], landmarks[PINKY_MCP])
    return away_from_index and away_from_palm


def classify_gesture(landmarks):
    """Return GESTURE_PEACE, GESTURE_SHAKA or GESTURE_NONE for one hand."""
    index = finger_extended(landmarks, INDEX_PIP, INDEX_TIP)
    middle = finger_extended(landmarks, MIDDLE_PIP, MIDDLE_TIP)
    ring = finger_extended(landmarks, RING_PIP, RING_TIP)
    pinky = finger_extended(landmarks, PINKY_PIP, PINKY_TIP)
    thumb = thumb_extended(landmarks)

    if index and middle and not ring and not pinky:
        return GESTURE_PEACE
    if thumb and pinky and not index and not middle and not ring:
        return GESTURE_SHAKA
    return GESTURE_NONE


def default_model_path():
    """Return the path of the MediaPipe hand landmarker model.

    Uses the GESTURE_MODEL_PATH variable (set in the Dockerfile), otherwise
    the copy installed with this package.
    """
    if 'GESTURE_MODEL_PATH' in os.environ:
        return os.environ['GESTURE_MODEL_PATH']
    try:
        share_dir = get_package_share_directory('fossbot_control')
        return os.path.join(share_dir, 'models', 'hand_landmarker.task')
    except PackageNotFoundError:
        return 'hand_landmarker.task'


class GestureNode(Node):
    def __init__(self):
        super().__init__('gesture_node')

        # Parameters, so the same node works with a local camera or a stream
        self.declare_parameter('camera_source', '0')
        self.declare_parameter('model_path', default_model_path())
        self.declare_parameter('cmd_vel_topic', '/cmd_vel')
        self.declare_parameter('gesture_topic', '/gesture')
        self.declare_parameter('angular_speed', 0.8)        # rad/s
        self.declare_parameter('frame_rate', 15.0)          # Hz
        self.declare_parameter('confirm_frames', 3)
        self.declare_parameter('show_preview', True)

        self.camera_source = self.get_parameter('camera_source').value
        model_path = self.get_parameter('model_path').value
        cmd_vel_topic = self.get_parameter('cmd_vel_topic').value
        gesture_topic = self.get_parameter('gesture_topic').value
        self.angular_speed = self.get_parameter('angular_speed').value
        frame_rate = self.get_parameter('frame_rate').value
        self.confirm_frames = self.get_parameter('confirm_frames').value
        self.show_preview = self.get_parameter('show_preview').value

        # MediaPipe Hand Landmarker in video mode (frames with timestamps)
        if not os.path.isfile(model_path):
            raise FileNotFoundError(
                f'Hand landmarker model not found: {model_path}. '
                'See README.md for the download command.')
        self.get_logger().info(f'Loading MediaPipe model from: {model_path}')
        options = vision.HandLandmarkerOptions(
            base_options=BaseOptions(model_asset_path=model_path),
            running_mode=vision.RunningMode.VIDEO,
            num_hands=1,
            min_hand_detection_confidence=0.6,
            min_tracking_confidence=0.5,
        )
        self.landmarker = vision.HandLandmarker.create_from_options(options)
        self.start_time = time.monotonic()
        self.last_timestamp_ms = -1

        # Open the camera now; timer_callback retries if this fails
        self.capture = None
        self.open_camera()

        # Gesture state: a gesture must be seen confirm_frames times in a row
        self.candidate = GESTURE_NONE
        self.candidate_count = 0
        self.active_gesture = GESTURE_NONE

        # /cmd_vel drives the robot, /gesture is shown on the dashboard
        self.cmd_publisher = self.create_publisher(Twist, cmd_vel_topic, 10)
        self.gesture_publisher = self.create_publisher(
            String, gesture_topic, 10)

        self.timer = self.create_timer(1.0 / frame_rate, self.timer_callback)
        self.get_logger().info('Gesture node has been started.')

    def open_camera(self):
        # A number means a local camera (/dev/videoN), anything else is a
        # file or stream URL, e.g. an MJPEG stream served from Windows
        source = self.camera_source
        if str(source).isdigit():
            source = int(source)
        self.capture = cv2.VideoCapture(source)
        if self.capture.isOpened():
            self.get_logger().info(f'Camera opened: {self.camera_source}')
        else:
            self.get_logger().error(
                f'Cannot open camera: {self.camera_source}, will retry')

    def timer_callback(self):
        if not self.capture.isOpened():
            self.capture.release()
            self.open_camera()
            return

        ok, frame = self.capture.read()
        if not ok:
            self.get_logger().warn('No frame from camera',
                                   throttle_duration_sec=5.0)
            return

        # Mirror the image, so moving your hand left moves it left on screen
        frame = cv2.flip(frame, 1)
        landmarks = self.detect_hand(frame)
        gesture = (classify_gesture(landmarks) if landmarks is not None
                   else GESTURE_NONE)
        self.update_gesture(gesture)

        if self.show_preview:
            self.draw_preview(frame, landmarks, gesture)

    def detect_hand(self, frame):
        """Run the hand landmarker, return the landmarks of one hand or None."""
        rgb = cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)
        image = mp.Image(image_format=mp.ImageFormat.SRGB, data=rgb)
        # VIDEO mode needs strictly increasing timestamps
        timestamp_ms = int((time.monotonic() - self.start_time) * 1000)
        timestamp_ms = max(timestamp_ms, self.last_timestamp_ms + 1)
        self.last_timestamp_ms = timestamp_ms
        try:
            result = self.landmarker.detect_for_video(image, timestamp_ms)
        except (ValueError, RuntimeError) as e:
            self.get_logger().error(f'Hand detection failed: {e}')
            return None
        if not result.hand_landmarks:
            return None
        return result.hand_landmarks[0]

    def update_gesture(self, gesture):
        # Debounce: count how many frames in a row show the same gesture
        if gesture == self.candidate:
            self.candidate_count += 1
        else:
            self.candidate = gesture
            self.candidate_count = 1

        if (self.candidate_count >= self.confirm_frames
                and self.candidate != self.active_gesture):
            self.active_gesture = self.candidate
            self.get_logger().info(f'Gesture: {self.active_gesture}')
            if self.active_gesture == GESTURE_NONE:
                # Send one stop command, then stay quiet so the click node
                # can drive
                self.cmd_publisher.publish(Twist())

        if self.active_gesture != GESTURE_NONE:
            self.cmd_publisher.publish(self.gesture_to_twist(
                self.active_gesture))

        msg = String()
        msg.data = self.active_gesture
        self.gesture_publisher.publish(msg)

    def gesture_to_twist(self, gesture):
        twist = Twist()
        if gesture == GESTURE_PEACE:
            twist.angular.z = self.angular_speed       # spin left
        elif gesture == GESTURE_SHAKA:
            twist.angular.z = -self.angular_speed      # spin right
        return twist

    def draw_preview(self, frame, landmarks, gesture):
        height, width = frame.shape[:2]
        if landmarks is not None:
            points = [(int(p.x * width), int(p.y * height)) for p in landmarks]
            for start, end in HAND_CONNECTIONS:
                cv2.line(frame, points[start], points[end], (255, 255, 255), 2)
            for point in points:
                cv2.circle(frame, point, 4, (0, 0, 255), -1)

        labels = {
            GESTURE_PEACE: 'PEACE -> spin left',
            GESTURE_SHAKA: 'SHAKA -> spin right',
            GESTURE_NONE: 'no gesture -> stop',
        }
        cv2.putText(frame, f'seen: {gesture}', (10, 30),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.7, (255, 255, 0), 2)
        cv2.putText(frame, labels[self.active_gesture], (10, 60),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 255, 0), 2)
        cv2.imshow(WINDOW_NAME, frame)
        cv2.waitKey(1)

    def stop(self):
        self.cmd_publisher.publish(Twist())

    def close(self):
        self.capture.release()
        self.landmarker.close()
        cv2.destroyAllWindows()


def main(args=None):
    # Handle Ctrl+C ourselves, so the context is still alive to send a stop
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    node = GestureNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if rclpy.ok():
            node.stop()
        node.close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
