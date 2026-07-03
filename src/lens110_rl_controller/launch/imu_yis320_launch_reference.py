'''
Description: robot dexterous hand launch script
Version: V1.0
Author: wei.zheng@corenetic.ai
Date: 2024-09-14 09:02:26
LastEditors: zw_1520@163.com
LastEditTime: 2025-12-08 16:11:57
Copyright (C) 2024-2050 Corenetic Technology Inc All rights reserved.
'''
from launch import LaunchDescription
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import os


def generate_launch_description():
    package_path = get_package_share_directory('robot_sensors')

    launch_description = LaunchDescription()

    robot_hand_node = Node(
        package='robot_sensors',
        executable='robot_sensors',
        name='robot_sensors',
        parameters=[{'serial_port': '/dev/ttyACM0'}],
    )

    launch_description.add_action(robot_hand_node)

    return launch_description
