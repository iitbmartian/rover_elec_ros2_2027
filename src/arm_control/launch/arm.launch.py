"""Shoulder + elbow arm on can1.

Everything on one machine:
    ros2 launch arm_control arm.launch.py
Hardware nodes on the Pi, GUI on your PC (same ROS_DOMAIN_ID, same network):
    Pi:  ros2 launch arm_control arm.launch.py gui:=false
    PC:  ros2 launch arm_control arm.launch.py hw:=false
Then open http://<machine running the GUI>:8080

can1 must be up first:  sudo ip link set can1 up type can bitrate 500000
arm_brakes runs with the python of the odrive venv (no need to activate it).
"""
import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    hw = IfCondition(LaunchConfiguration('hw'))
    return LaunchDescription([
        DeclareLaunchArgument('hw', default_value='true', description='can_controller_1, arm_brakes, odrive_can'),
        DeclareLaunchArgument('gui', default_value='true', description='arm_gui web server'),
        DeclareLaunchArgument('odrive_python', default_value=os.path.expanduser('~/odrive_venv/venv/bin/python3')),

        Node(package='can_controller', executable='can_controller_1', name='CAN_Controller_1',
             condition=hw, output='screen'),
        Node(package='arm_control', executable='arm_brakes', name='Arm_Brakes',
             prefix=LaunchConfiguration('odrive_python'), condition=hw, output='screen'),
        Node(package='can_controller', executable='odrive_can', name='ODrive_CAN',
             condition=hw, output='screen'),
        Node(package='arm_control', executable='arm_gui', name='arm_gui',
             condition=IfCondition(LaunchConfiguration('gui')), output='screen'),
    ])
