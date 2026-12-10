# Copyright (c) 2026 Neobotix GmbH
# SPDX-License-Identifier: MIT

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        Node(
            package='neo_docking2',
            executable='contour_matching_example',
            name='contour_matching_example',
            output='screen',
            parameters=[os.path.join(
                get_package_share_directory('neo_docking2'),
                'launch', 'contour_matching_example.yaml')],
        ),
    ])
