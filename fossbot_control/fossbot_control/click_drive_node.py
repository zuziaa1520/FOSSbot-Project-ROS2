"""Click-to-drive control for the FOSSBot.

Opens a window with the robot's camera image. Clicking in the window drives
the robot: the further up from the centre you click, the faster it goes
forward (below the centre it reverses), and the further left or right, the
faster it turns. Right click, space or 's' stops the robot, 'q' closes the
node.

    ros2 run fossbot_control click_drive_node
"""
import cv2
from geometry_msgs.msg import Twist
import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import Image

WINDOW_NAME = 'FOSSBot click-to-drive'


def image_msg_to_bgr(msg):
    """Convert a sensor_msgs/Image (rgb8, bgr8 or mono8) to a BGR array.

    Done by hand instead of with cv_bridge, so the node does not depend on
    the NumPy version cv_bridge was compiled against.
    """
    data = np.frombuffer(msg.data, dtype=np.uint8)
    if msg.encoding in ('rgb8', 'bgr8'):
        rows = data.reshape(msg.height, msg.step)[:, :msg.width * 3]
        image = rows.reshape(msg.height, msg.width, 3)
        if msg.encoding == 'rgb8':
            image = cv2.cvtColor(image, cv2.COLOR_RGB2BGR)
        return image
    if msg.encoding == 'mono8':
        rows = data.reshape(msg.height, msg.step)[:, :msg.width]
        return cv2.cvtColor(rows, cv2.COLOR_GRAY2BGR)
    raise ValueError(f'Unsupported image encoding: {msg.encoding}')


class ClickDriveNode(Node):
    def __init__(self):
        super().__init__('click_drive_node')

        # Parameters, so topics and speeds can be changed from a launch file
        self.declare_parameter('image_topic', '/camera/image_raw')
        self.declare_parameter('cmd_vel_topic', '/cmd_vel')
        self.declare_parameter('max_linear_speed', 0.3)     # m/s
        self.declare_parameter('max_angular_speed', 1.5)    # rad/s
        self.declare_parameter('dead_zone', 0.1)            # 0-1, ignored centre area
        self.declare_parameter('window_width', 640)
        self.declare_parameter('window_height', 480)
        self.declare_parameter('publish_rate', 10.0)        # Hz

        image_topic = self.get_parameter('image_topic').value
        cmd_vel_topic = self.get_parameter('cmd_vel_topic').value
        self.max_linear = self.get_parameter('max_linear_speed').value
        self.max_angular = self.get_parameter('max_angular_speed').value
        self.dead_zone = self.get_parameter('dead_zone').value
        self.width = self.get_parameter('window_width').value
        self.height = self.get_parameter('window_height').value
        publish_rate = self.get_parameter('publish_rate').value

        # Latest camera frame and the current command
        self.frame = None
        self.command = Twist()
        self.driving = False
        self.target = None

        # The camera image is only used as the window background
        self.subscriber = self.create_subscription(
            Image,
            image_topic,
            self.image_callback,
            10
        )
        self.publisher = self.create_publisher(Twist, cmd_vel_topic, 10)

        # The OpenCV window must be refreshed from the same thread that
        # created it, so the GUI runs in a timer of this node
        cv2.namedWindow(WINDOW_NAME)
        cv2.setMouseCallback(WINDOW_NAME, self.mouse_callback)
        self.gui_timer = self.create_timer(0.05, self.gui_callback)
        self.cmd_timer = self.create_timer(1.0 / publish_rate,
                                           self.publish_callback)

        self.get_logger().info(
            f'Click-to-drive started, publishing on {cmd_vel_topic}. '
            'Left click to drive, right click / space to stop, q to quit.')

    def image_callback(self, msg):
        try:
            self.frame = image_msg_to_bgr(msg)
        except ValueError as e:
            self.get_logger().warn(str(e), throttle_duration_sec=5.0)

    def mouse_callback(self, event, x, y, flags, param):
        # Left click, or dragging with the left button held, sets a target
        if event == cv2.EVENT_LBUTTONDOWN or (
                event == cv2.EVENT_MOUSEMOVE
                and flags & cv2.EVENT_FLAG_LBUTTON):
            self.set_target(x, y)
        elif event == cv2.EVENT_RBUTTONDOWN:
            self.stop()

    def set_target(self, x, y):
        """Turn a click position into a linear and angular velocity."""
        # Normalise to [-1, 1]: right and up are positive
        nx = (x - self.width / 2) / (self.width / 2)
        ny = (self.height / 2 - y) / (self.height / 2)
        nx = 0.0 if abs(nx) < self.dead_zone else float(np.clip(nx, -1, 1))
        ny = 0.0 if abs(ny) < self.dead_zone else float(np.clip(ny, -1, 1))

        self.command = Twist()
        self.command.linear.x = ny * self.max_linear
        # Positive angular.z turns left, so clicking right gives a negative z
        self.command.angular.z = -nx * self.max_angular
        self.driving = True
        self.target = (x, y)
        self.get_logger().info(
            f'Drive: linear={self.command.linear.x:.2f} m/s, '
            f'angular={self.command.angular.z:.2f} rad/s')

    def stop(self):
        """Stop the robot and publish a single zero command."""
        if self.driving:
            self.get_logger().info('Stop')
        self.driving = False
        self.target = None
        self.command = Twist()
        self.publisher.publish(Twist())

    def publish_callback(self):
        # Publish only while driving, so the node does not fight with
        # other command sources (e.g. the gesture node) when idle
        if self.driving:
            self.publisher.publish(self.command)

    def gui_callback(self):
        if self.frame is not None:
            canvas = cv2.resize(self.frame, (self.width, self.height))
        else:
            canvas = np.full((self.height, self.width, 3), 60, np.uint8)
            cv2.putText(canvas, 'Waiting for camera image...', (20, 40),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.7, (200, 200, 200), 2)
        self.draw_overlay(canvas)
        cv2.imshow(WINDOW_NAME, canvas)

        key = cv2.waitKey(1) & 0xFF
        if key in (ord(' '), ord('s')):
            self.stop()
        elif key == ord('q'):
            self.get_logger().info('Quit requested')
            raise KeyboardInterrupt

    def draw_overlay(self, canvas):
        cx, cy = self.width // 2, self.height // 2
        dz_x = int(self.dead_zone * cx)
        dz_y = int(self.dead_zone * cy)
        # Crosshair and dead zone in the middle of the window
        cv2.line(canvas, (cx, 0), (cx, self.height), (255, 255, 255), 1)
        cv2.line(canvas, (0, cy), (self.width, cy), (255, 255, 255), 1)
        cv2.rectangle(canvas, (cx - dz_x, cy - dz_y), (cx + dz_x, cy + dz_y),
                      (0, 255, 255), 1)
        if self.target is not None:
            cv2.arrowedLine(canvas, (cx, cy), self.target, (0, 255, 0), 2)
        text = (f'v={self.command.linear.x:+.2f} m/s  '
                f'w={self.command.angular.z:+.2f} rad/s')
        cv2.putText(canvas, text, (10, self.height - 15),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 0), 2)


def main(args=None):
    # Handle Ctrl+C ourselves (like the simulator's sim_hw_node), so the
    # context is still alive to send a final stop command
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    node = ClickDriveNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        # Leave the robot stopped when the node exits
        if rclpy.ok():
            node.stop()
        cv2.destroyAllWindows()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
