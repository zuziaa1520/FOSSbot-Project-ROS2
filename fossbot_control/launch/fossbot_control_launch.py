"""Start the FOSSBot control nodes, optionally together with the simulator.

Examples:
    # Only the control nodes (simulator already running elsewhere):
    ros2 launch fossbot_control fossbot_control_launch.py

    # Simulator + control nodes in one go (needs FOSSBotEduSim installed):
    ros2 launch fossbot_control fossbot_control_launch.py use_sim:=true

    # Without the webcam, e.g. to test click-to-drive only:
    ros2 launch fossbot_control fossbot_control_launch.py gesture:=false
"""
import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.actions import IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch.substitutions import PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    use_sim = LaunchConfiguration('use_sim')
    world = LaunchConfiguration('world')
    use_click = LaunchConfiguration('click')
    use_gesture = LaunchConfiguration('gesture')
    use_dashboard = LaunchConfiguration('dashboard')
    camera_source = LaunchConfiguration('camera_source')
    show_preview = LaunchConfiguration('show_preview')
    cmd_vel_topic = LaunchConfiguration('cmd_vel_topic')

    # The simulator from FOSSBotEduSim (Lab 05). FindPackageShare is only
    # resolved when use_sim is true, so this file also works without it.
    sim_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([
                FindPackageShare('fossbot_educational_description'),
                'launch',
                'single.launch.py'
            ])
        ),
        launch_arguments={'world': world}.items(),
        condition=IfCondition(use_sim)
    )

    # Click-to-drive window
    click_drive_node = Node(
        package='fossbot_control',
        executable='click_drive_node',
        name='click_drive_node',
        output='screen',
        parameters=[{'cmd_vel_topic': cmd_vel_topic}],
        condition=IfCondition(use_click)
    )

    # Gesture control from the webcam
    gesture_node = Node(
        package='fossbot_control',
        executable='gesture_node',
        name='gesture_node',
        output='screen',
        parameters=[{
            'cmd_vel_topic': cmd_vel_topic,
            # Keep the camera source a string, also for '0'
            'camera_source': ParameterValue(camera_source, value_type=str),
            'show_preview': show_preview,
        }],
        condition=IfCondition(use_gesture)
    )

    # Matplotlib dashboard
    dashboard_node = Node(
        package='fossbot_control',
        executable='dashboard_node',
        name='dashboard_node',
        output='screen',
        parameters=[{'cmd_vel_topic': cmd_vel_topic}],
        condition=IfCondition(use_dashboard)
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'use_sim', default_value='false',
            description='Also start the FOSSBotEduSim simulator'),
        DeclareLaunchArgument(
            'world', default_value='simple_shapes.sdf',
            description='Simulator world (used only with use_sim:=true)'),
        DeclareLaunchArgument(
            'click', default_value='true',
            description='Start the click-to-drive node'),
        DeclareLaunchArgument(
            'gesture', default_value='true',
            description='Start the gesture node'),
        DeclareLaunchArgument(
            'dashboard', default_value='true',
            description='Start the matplotlib dashboard'),
        DeclareLaunchArgument(
            'camera_source',
            default_value=os.environ.get('CAMERA_SOURCE', '0'),
            description='Camera index (0 = /dev/video0) or a stream URL'),
        DeclareLaunchArgument(
            'show_preview', default_value='true',
            description='Show the gesture camera preview window'),
        DeclareLaunchArgument(
            'cmd_vel_topic', default_value='/cmd_vel',
            description='Topic the control nodes publish Twist messages on'),
        sim_launch,
        click_drive_node,
        gesture_node,
        dashboard_node,
    ])
