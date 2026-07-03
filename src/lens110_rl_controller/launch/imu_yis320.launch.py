'''
Description: YIS320 IMU launch script for LENS110 RL Controller
Version: V1.0
Date: 2025-12-08
Copyright (C) 2024-2050 Lens All rights reserved.
'''
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    launch_description = LaunchDescription()

    yis320_imu_node = Node(
        package='lens110_rl_controller',
        executable='yis320_imu_node',
        name='yis320_imu_node',
        output='screen',
        parameters=[{
            'serial_port': '/dev/ttyACM0',
            'topic_name': '/imu',
            'frame_id': 'imu_link',
        }],
    )

    launch_description.add_action(yis320_imu_node)

    return launch_description
