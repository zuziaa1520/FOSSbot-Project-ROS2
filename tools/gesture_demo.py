"""Try the gesture recognition on any computer, without ROS.

Uses the same gesture rules as fossbot_control/gesture_node.py, but instead
of sending commands to a robot it draws a small robot that spins on screen.
Works on Windows, macOS and Linux with plain Python:

    pip install mediapipe opencv-python
    python tools/gesture_demo.py

Peace sign = spin left, shaka = spin right, anything else = stop.
Press q to quit.
"""
import argparse
import math
import os
import sys
import time
import types
import urllib.request

import cv2
import mediapipe as mp
from mediapipe.tasks.python import BaseOptions
from mediapipe.tasks.python import vision

MODEL_URL = ('https://storage.googleapis.com/mediapipe-models/hand_landmarker/'
             'hand_landmarker/float16/latest/hand_landmarker.task')
HERE = os.path.dirname(os.path.abspath(__file__))
MODEL_PATH = os.path.join(HERE, 'hand_landmarker.task')


def import_gesture_rules():
    """Import classify_gesture from the ROS node without having ROS.

    The node imports rclpy and ROS messages at the top, so empty stand-in
    modules are registered first. Only the pure-Python gesture rules are used.
    """
    fake = ['rclpy', 'rclpy.executors', 'rclpy.node', 'rclpy.signals',
            'geometry_msgs', 'geometry_msgs.msg', 'std_msgs', 'std_msgs.msg',
            'ament_index_python', 'ament_index_python.packages']
    for name in fake:
        sys.modules.setdefault(name, types.ModuleType(name))
    sys.modules['rclpy.executors'].ExternalShutdownException = Exception
    sys.modules['rclpy.node'].Node = object
    sys.modules['rclpy.signals'].SignalHandlerOptions = None
    sys.modules['geometry_msgs.msg'].Twist = object
    sys.modules['std_msgs.msg'].String = object
    packages = sys.modules['ament_index_python.packages']
    packages.get_package_share_directory = None
    packages.PackageNotFoundError = Exception

    sys.path.insert(0, os.path.join(HERE, '..', 'fossbot_control'))
    from fossbot_control import gesture_node
    return gesture_node


def draw_robot(frame, heading, gesture_text):
    """Draw a top view of the robot in the corner, pointing at heading."""
    cx, cy, r = frame.shape[1] - 80, 80, 50
    cv2.circle(frame, (cx, cy), r, (40, 40, 40), -1)
    cv2.circle(frame, (cx, cy), r, (255, 255, 255), 2)
    # Heading 0 = up; positive = turned left (counter-clockwise)
    tip = (int(cx - r * math.sin(heading)), int(cy - r * math.cos(heading)))
    cv2.arrowedLine(frame, (cx, cy), tip, (0, 255, 0), 3, tipLength=0.3)
    cv2.putText(frame, gesture_text, (cx - 75, cy + r + 25),
                cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 0), 1)


def main():
    parser = argparse.ArgumentParser(description='Gesture demo without ROS')
    parser.add_argument('--camera', '-c', default='0',
                        help='Camera index or stream URL (default: 0)')
    parser.add_argument('--speed', type=float, default=0.8,
                        help='Spin speed in rad/s (default: 0.8)')
    args = parser.parse_args()

    rules = import_gesture_rules()

    if not os.path.isfile(MODEL_PATH):
        print(f'Downloading the hand model to {MODEL_PATH} ...')
        urllib.request.urlretrieve(MODEL_URL, MODEL_PATH)

    options = vision.HandLandmarkerOptions(
        base_options=BaseOptions(model_asset_path=MODEL_PATH),
        running_mode=vision.RunningMode.VIDEO,
        num_hands=1,
        min_hand_detection_confidence=0.6,
        min_tracking_confidence=0.5,
    )
    landmarker = vision.HandLandmarker.create_from_options(options)

    source = int(args.camera) if args.camera.isdigit() else args.camera
    capture = cv2.VideoCapture(source)
    if not capture.isOpened():
        print(f'Cannot open camera {args.camera}')
        return

    # Same debounce as the node: 3 frames in a row to switch gesture
    candidate, count, active = rules.GESTURE_NONE, 0, rules.GESTURE_NONE
    heading = 0.0
    start = last = time.monotonic()
    actions = {
        rules.GESTURE_PEACE: ('spin left', 1.0),
        rules.GESTURE_SHAKA: ('spin right', -1.0),
        rules.GESTURE_NONE: ('stop', 0.0),
    }
    print('Show a peace sign or a shaka to the camera. Press q to quit.')

    while True:
        ok, frame = capture.read()
        if not ok:
            print('No frame from camera')
            break
        frame = cv2.flip(frame, 1)
        now = time.monotonic()

        rgb = cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)
        image = mp.Image(image_format=mp.ImageFormat.SRGB, data=rgb)
        result = landmarker.detect_for_video(image, int((now - start) * 1000))
        hand = result.hand_landmarks[0] if result.hand_landmarks else None
        gesture = (rules.classify_gesture(hand) if hand is not None
                   else rules.GESTURE_NONE)

        if gesture == candidate:
            count += 1
        else:
            candidate, count = gesture, 1
        if count >= 3 and candidate != active:
            active = candidate
            print(f'Gesture: {active} -> robot would {actions[active][0]}')

        # Spin the on-screen robot like the real one would
        heading += actions[active][1] * args.speed * (now - last)
        last = now

        height, width = frame.shape[:2]
        if hand is not None:
            points = [(int(p.x * width), int(p.y * height)) for p in hand]
            for a, b in rules.HAND_CONNECTIONS:
                cv2.line(frame, points[a], points[b], (255, 255, 255), 2)
            for point in points:
                cv2.circle(frame, point, 4, (0, 0, 255), -1)
        cv2.putText(frame, f'seen: {gesture}', (10, 30),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.7, (255, 255, 0), 2)
        cv2.putText(frame, f'robot: {actions[active][0]}', (10, 60),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 255, 0), 2)
        draw_robot(frame, heading, actions[active][0])

        cv2.imshow('Gesture demo (q to quit)', frame)
        if cv2.waitKey(1) & 0xFF == ord('q'):
            break

    capture.release()
    landmarker.close()
    cv2.destroyAllWindows()


if __name__ == '__main__':
    main()
