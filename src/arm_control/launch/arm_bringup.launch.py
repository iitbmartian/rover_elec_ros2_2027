"""Arm hardware bringup: can_controller + arm_brakes (+ odrive_can).

Velocity testing:
    ros2 launch arm_control arm_bringup.launch.py
    ros2 run arm_control arm_test --ros-args -p shoulder_vel:=0.1 -p elbow_vel:=0.0
Calibration (odrive_can must NOT run):
    ros2 launch arm_control arm_bringup.launch.py with_odrive_can:=false
    ros2 run arm_control arm_calibrate
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    channel = LaunchConfiguration('channel')
    return LaunchDescription([
        DeclareLaunchArgument('channel', default_value='can0'),
        DeclareLaunchArgument('odrive_interface', default_value='can:can0',
                              description='odrive package interface for arm_brakes'),
        DeclareLaunchArgument('with_odrive_can', default_value='true',
                              description='false for calibration'),

        Node(package='can_controller', executable='can_controller', name='CAN_Controller',
             parameters=[{'channel': channel}], output='screen'),
        Node(package='arm_control', executable='arm_brakes', name='Arm_Brakes',
             parameters=[{'interface': LaunchConfiguration('odrive_interface')}], output='screen'),
        Node(package='can_controller', executable='odrive_can', name='ODrive_CAN',
             condition=IfCondition(LaunchConfiguration('with_odrive_can')), output='screen'),
    ])
