#!/usr/bin/env python3
"""
Wall Follower Launch File
==========================

This launch file starts the wall following behavior with
configurable parameters.

RUN THIS LAUNCH FILE:
    ros2 launch ros2_learning_bot 03_wall_follower.launch.py

CUSTOMIZE BEHAVIOR:
    ros2 launch ros2_learning_bot 03_wall_follower.launch.py \\
        wall_distance:=0.4 linear_speed:=0.1 kp:=2.0

WHAT IT DOES:
    1. Starts wall_follower node
    2. Optionally starts sensor_visualizer for debugging
    3. Robot will follow walls on its right side
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    """Generate launch description for wall follower."""

    # =========================================================================
    # LAUNCH ARGUMENTS
    # =========================================================================

    use_sim_time_arg = DeclareLaunchArgument(
        'use_sim_time',
        default_value='true',
        description='Use simulation clock'
    )

    # Wall follower parameters
    wall_distance_arg = DeclareLaunchArgument(
        'wall_distance',
        default_value='0.35',
        description='Target distance from wall (meters)'
    )

    linear_speed_arg = DeclareLaunchArgument(
        'linear_speed',
        default_value='0.12',
        description='Forward velocity (m/s)'
    )

    kp_arg = DeclareLaunchArgument(
        'kp',
        default_value='1.5',
        description='Proportional gain for wall distance control'
    )

    # Visualization option
    visualize_arg = DeclareLaunchArgument(
        'visualize',
        default_value='true',
        description='Start sensor visualizer for debugging'
    )

    # =========================================================================
    # NODES
    # =========================================================================

    # Wall Follower Node
    wall_follower_node = Node(
        package='ros2_learning_bot',
        executable='wall_follower',
        name='wall_follower',
        output='screen',
        parameters=[{
            'use_sim_time': LaunchConfiguration('use_sim_time'),
            'wall_distance': LaunchConfiguration('wall_distance'),
            'linear_speed': LaunchConfiguration('linear_speed'),
            'kp': LaunchConfiguration('kp'),
        }],
    )

    # Sensor Visualizer (optional, for debugging)
    sensor_visualizer_node = Node(
        package='ros2_learning_bot',
        executable='sensor_visualizer',
        name='sensor_visualizer',
        output='screen',
        condition=IfCondition(LaunchConfiguration('visualize')),
        parameters=[{
            'use_sim_time': LaunchConfiguration('use_sim_time'),
        }],
    )

    # =========================================================================
    # LOG INFO
    # =========================================================================

    log_info = LogInfo(
        msg=[
            '\n',
            '╔══════════════════════════════════════════════════════════╗\n',
            '║              WALL FOLLOWER LAUNCHED                       ║\n',
            '╠══════════════════════════════════════════════════════════╣\n',
            '║  The robot will follow walls on its RIGHT side.          ║\n',
            '║                                                          ║\n',
            '║  Parameters (set via launch args):                       ║\n',
            '║    wall_distance: Target distance from wall              ║\n',
            '║    linear_speed:  Forward velocity                       ║\n',
            '║    kp:            Proportional gain                      ║\n',
            '║                                                          ║\n',
            '║  Watch in RViz: Add MarkerArray display                  ║\n',
            '╚══════════════════════════════════════════════════════════╝\n',
        ]
    )

    # =========================================================================
    # LAUNCH DESCRIPTION
    # =========================================================================

    return LaunchDescription([
        # Arguments
        use_sim_time_arg,
        wall_distance_arg,
        linear_speed_arg,
        kp_arg,
        visualize_arg,

        # Info
        log_info,

        # Nodes
        wall_follower_node,
        sensor_visualizer_node,
    ])
