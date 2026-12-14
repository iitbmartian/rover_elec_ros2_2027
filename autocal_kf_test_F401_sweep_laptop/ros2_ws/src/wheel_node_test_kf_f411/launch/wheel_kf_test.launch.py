"""
Everything that runs on the LAPTOP: the bridge, the teleop node and the joystick.
The Raspberry Pi runs only can_controller and mobility_can (see STEPS.md).
    ros2 launch wheel_node_test_kf_f411 wheel_kf_test.launch.py            # with a joystick
    ros2 launch wheel_node_test_kf_f411 wheel_kf_test.launch.py joy:=false # keyboard_joy instead
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg = 'wheel_node_test_kf_f411'
    return LaunchDescription([
        DeclareLaunchArgument('joy', default_value='true'),
        Node(package=pkg, executable='fused_data_can_bridge', name='fused_data_can_bridge', output='screen'),
        Node(package=pkg, executable='wheel_teleop_node', name='wheel_teleop_node', output='screen'),
        Node(package='joy', executable='joy_node', output='screen',
             condition=IfCondition(LaunchConfiguration('joy'))),
    ])
