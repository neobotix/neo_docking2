# Copyright (c) 2026 Neobotix GmbH
# SPDX-License-Identifier: MIT

"""Run contour matching and look up the accepted contour in a chosen frame."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    """Configure the matcher output frame separately from the TF lookup frame."""
    default_config = os.path.join(
        get_package_share_directory('neo_docking2'),
        'launch', 'contour_matching_example.yaml')
    return LaunchDescription([
        DeclareLaunchArgument('params_file', default_value=default_config),
        DeclareLaunchArgument('scan_topic', default_value='/scan'),
        DeclareLaunchArgument('frame_id', default_value='odom'),
        DeclareLaunchArgument('lookup_frame', default_value='base_link'),
        DeclareLaunchArgument('send_map_transforms', default_value='true'),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        Node(
            package='neo_docking2',
            executable='contour_matching_example',
            name='contour_matching_example',
            output='screen',
            parameters=[LaunchConfiguration('params_file'), {
                'scan_topic': ParameterValue(LaunchConfiguration('scan_topic'), value_type=str),
                'frame_id': ParameterValue(LaunchConfiguration('frame_id'), value_type=str),
                'lookup_frame': ParameterValue(
                    LaunchConfiguration('lookup_frame'), value_type=str),
                'send_map_transforms': ParameterValue(
                    LaunchConfiguration('send_map_transforms'), value_type=bool),
                'use_sim_time': ParameterValue(
                    LaunchConfiguration('use_sim_time'), value_type=bool),
            }],
        ),
    ])
