# SPDX-FileCopyrightText: 2026 Yusuke Kimura
# SPDX-License-Identifier: MIT

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description() -> LaunchDescription:
    return LaunchDescription([
        DeclareLaunchArgument('publish_rate', default_value='20.0'),
        DeclareLaunchArgument('max_linear_vel', default_value='0.5'),
        DeclareLaunchArgument('max_lateral_vel', default_value='0.0'),
        DeclareLaunchArgument('max_angular_vel', default_value='1.5'),
        DeclareLaunchArgument('max_linear_accel', default_value='1.0'),
        DeclareLaunchArgument('max_lateral_accel', default_value='1.0'),
        DeclareLaunchArgument('max_angular_accel', default_value='3.0'),
        DeclareLaunchArgument('watchdog_timeout', default_value='0.5'),
        Node(
            package='cmd_vel_guard',
            executable='guard_node',
            name='cmd_vel_guard',
            output='screen',
            parameters=[{
                'publish_rate': ParameterValue(
                    LaunchConfiguration('publish_rate'), value_type=float
                ),
                'max_linear_vel': ParameterValue(
                    LaunchConfiguration('max_linear_vel'), value_type=float
                ),
                'max_lateral_vel': ParameterValue(
                    LaunchConfiguration('max_lateral_vel'), value_type=float
                ),
                'max_angular_vel': ParameterValue(
                    LaunchConfiguration('max_angular_vel'), value_type=float
                ),
                'max_linear_accel': ParameterValue(
                    LaunchConfiguration('max_linear_accel'), value_type=float
                ),
                'max_lateral_accel': ParameterValue(
                    LaunchConfiguration('max_lateral_accel'), value_type=float
                ),
                'max_angular_accel': ParameterValue(
                    LaunchConfiguration('max_angular_accel'), value_type=float
                ),
                'watchdog_timeout': ParameterValue(
                    LaunchConfiguration('watchdog_timeout'), value_type=float
                ),
            }],
        ),
    ])
