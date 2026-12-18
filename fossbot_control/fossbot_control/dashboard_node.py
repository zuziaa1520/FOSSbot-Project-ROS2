"""Live matplotlib dashboard for the FOSSBot.

Shows four panels, refreshed a few times per second:
    1. robot trajectory from /odom,
    2. commanded linear and angular velocity from /cmd_vel over time,
    3. the current LIDAR scan from /scan (polar plot),
    4. a status panel: active gesture, speeds and the closest obstacle.

    ros2 run fossbot_control dashboard_node
"""
from collections import deque
import math
import threading
import time

from geometry_msgs.msg import Twist
from matplotlib.animation import FuncAnimation
import matplotlib.pyplot as plt
from nav_msgs.msg import Odometry
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String


def yaw_from_quaternion(q):
    """Rotation around the z axis (heading) from a quaternion."""
    siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
    cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.atan2(siny_cosp, cosy_cosp)


class DashboardNode(Node):
    def __init__(self):
        super().__init__('dashboard_node')

        # Parameters: topic names and how much history to show
        self.declare_parameter('odom_topic', '/odom')
        self.declare_parameter('cmd_vel_topic', '/cmd_vel')
        self.declare_parameter('scan_topic', '/scan')
        self.declare_parameter('gesture_topic', '/gesture')
        self.declare_parameter('history_seconds', 30.0)
        self.declare_parameter('max_trajectory_points', 5000)

        odom_topic = self.get_parameter('odom_topic').value
        cmd_vel_topic = self.get_parameter('cmd_vel_topic').value
        scan_topic = self.get_parameter('scan_topic').value
        gesture_topic = self.get_parameter('gesture_topic').value
        self.history_seconds = self.get_parameter('history_seconds').value
        max_points = self.get_parameter('max_trajectory_points').value

        # Data shared between the ROS thread and the matplotlib thread
        self.lock = threading.Lock()
        self.start_time = time.monotonic()
        self.trajectory_x = deque(maxlen=max_points)
        self.trajectory_y = deque(maxlen=max_points)
        self.yaw = 0.0
        self.cmd_time = deque()
        self.cmd_linear = deque()
        self.cmd_angular = deque()
        self.scan_angles = []
        self.scan_ranges = []
        self.min_distance = None
        self.gesture = 'none'

        # One subscriber per topic, each callback stores the latest data
        self.create_subscription(Odometry, odom_topic, self.odom_callback, 10)
        self.create_subscription(Twist, cmd_vel_topic, self.cmd_callback, 10)
        self.create_subscription(LaserScan, scan_topic, self.scan_callback, 10)
        self.create_subscription(
            String, gesture_topic, self.gesture_callback, 10)

        self.get_logger().info('Dashboard node has been started.')

    def odom_callback(self, msg):
        position = msg.pose.pose.position
        with self.lock:
            self.trajectory_x.append(position.x)
            self.trajectory_y.append(position.y)
            self.yaw = yaw_from_quaternion(msg.pose.pose.orientation)

    def cmd_callback(self, msg):
        now = time.monotonic() - self.start_time
        with self.lock:
            self.cmd_time.append(now)
            self.cmd_linear.append(msg.linear.x)
            self.cmd_angular.append(msg.angular.z)
            # Forget samples older than the plotted time window
            while self.cmd_time and now - self.cmd_time[0] > self.history_seconds:
                self.cmd_time.popleft()
                self.cmd_linear.popleft()
                self.cmd_angular.popleft()

    def scan_callback(self, msg):
        angles = []
        ranges = []
        for i, r in enumerate(msg.ranges):
            # Skip inf / nan and readings outside the sensor's range
            if math.isfinite(r) and msg.range_min <= r <= msg.range_max:
                angles.append(msg.angle_min + i * msg.angle_increment)
                ranges.append(r)
        with self.lock:
            self.scan_angles = angles
            self.scan_ranges = ranges
            self.min_distance = min(ranges) if ranges else None

    def gesture_callback(self, msg):
        with self.lock:
            self.gesture = msg.data

    def snapshot(self):
        """Copy of the current data, taken under the lock."""
        with self.lock:
            return {
                'x': list(self.trajectory_x),
                'y': list(self.trajectory_y),
                'yaw': self.yaw,
                't': list(self.cmd_time),
                'linear': list(self.cmd_linear),
                'angular': list(self.cmd_angular),
                'angles': list(self.scan_angles),
                'ranges': list(self.scan_ranges),
                'min_distance': self.min_distance,
                'gesture': self.gesture,
            }


class Dashboard:
    """The matplotlib window. Runs in the main thread."""

    def __init__(self, node):
        self.node = node
        self.figure = plt.figure('FOSSBot dashboard', figsize=(11, 8))

        # 1. Trajectory
        self.ax_traj = self.figure.add_subplot(2, 2, 1)
        self.ax_traj.set_title('Trajectory (/odom)')
        self.ax_traj.set_xlabel('x [m]')
        self.ax_traj.set_ylabel('y [m]')
        self.ax_traj.set_aspect('equal', adjustable='datalim')
        self.ax_traj.grid(True)
        (self.traj_line,) = self.ax_traj.plot([], [], 'b-', linewidth=1)
        (self.robot_marker,) = self.ax_traj.plot([], [], 'ro')
        self.heading_arrow = None

        # 2. Velocity commands
        self.ax_cmd = self.figure.add_subplot(2, 2, 2)
        self.ax_cmd.set_title('Velocity commands (/cmd_vel)')
        self.ax_cmd.set_xlabel('time [s]')
        self.ax_cmd.grid(True)
        (self.linear_line,) = self.ax_cmd.plot([], [], label='linear.x [m/s]')
        (self.angular_line,) = self.ax_cmd.plot(
            [], [], label='angular.z [rad/s]')
        self.ax_cmd.legend(loc='upper left')

        # 3. LIDAR scan
        self.ax_scan = self.figure.add_subplot(2, 2, 3, projection='polar')
        self.ax_scan.set_title('LIDAR (/scan)')
        self.ax_scan.set_theta_zero_location('N')   # robot front points up
        (self.scan_points,) = self.ax_scan.plot([], [], 'r.', markersize=3)

        # 4. Status text
        self.ax_status = self.figure.add_subplot(2, 2, 4)
        self.ax_status.set_title('Status')
        self.ax_status.axis('off')
        self.status_text = self.ax_status.text(
            0.05, 0.9, '', fontsize=14, va='top', family='monospace')

        self.figure.tight_layout()

    def update(self, _frame):
        data = self.node.snapshot()

        # Trajectory with the current position and heading
        self.traj_line.set_data(data['x'], data['y'])
        if data['x']:
            x, y, yaw = data['x'][-1], data['y'][-1], data['yaw']
            self.robot_marker.set_data([x], [y])
            if self.heading_arrow is not None:
                self.heading_arrow.remove()
            self.heading_arrow = self.ax_traj.arrow(
                x, y, 0.3 * math.cos(yaw), 0.3 * math.sin(yaw),
                head_width=0.08, color='r')
            self.ax_traj.relim()
            self.ax_traj.autoscale_view()

        # Velocity history
        self.linear_line.set_data(data['t'], data['linear'])
        self.angular_line.set_data(data['t'], data['angular'])
        if data['t']:
            t_end = data['t'][-1]
            self.ax_cmd.set_xlim(max(0.0, t_end - self.node.history_seconds),
                                 max(t_end, 1.0))
            self.ax_cmd.relim()
            self.ax_cmd.autoscale_view(scalex=False)

        # LIDAR points
        self.scan_points.set_data(data['angles'], data['ranges'])
        if data['ranges']:
            self.ax_scan.set_rmax(max(data['ranges']) * 1.1)

        # Status panel
        linear = data['linear'][-1] if data['linear'] else 0.0
        angular = data['angular'][-1] if data['angular'] else 0.0
        if data['min_distance'] is None:
            obstacle = 'none in range'
        else:
            obstacle = f'{data["min_distance"]:.2f} m'
        self.status_text.set_text(
            f'Gesture:       {data["gesture"]}\n\n'
            f'Linear speed:  {linear:+.2f} m/s\n'
            f'Angular speed: {angular:+.2f} rad/s\n\n'
            f'Closest obstacle: {obstacle}')

        return (self.traj_line, self.robot_marker, self.linear_line,
                self.angular_line, self.scan_points, self.status_text)


def main(args=None):
    rclpy.init(args=args)
    node = DashboardNode()

    # ROS callbacks run in a background thread, matplotlib in the main one
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    ros_thread = threading.Thread(target=executor.spin, daemon=True)
    ros_thread.start()

    dashboard = Dashboard(node)
    # Keep a reference to the animation, otherwise it is garbage collected
    animation = FuncAnimation(dashboard.figure, dashboard.update,
                              interval=200, cache_frame_data=False)
    try:
        plt.show()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        del animation
        executor.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
