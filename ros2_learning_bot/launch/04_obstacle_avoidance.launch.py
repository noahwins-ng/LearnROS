#!/usr/bin/env python3
"""
Obstacle Avoidance Launch File
===============================

This launch file starts the obstacle avoidance behavior with
configurable parameters and optional visualization.

RUN THIS LAUNCH FILE:
    ros2 launch ros2_learning_bot 04_obstacle_avoidance.launch.py

WHAT IT DOES:
    1. Starts obstacle_avoider node
    2. Optionally starts sensor_visualizer
    3. Robot will navigate avoiding obstacles
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    """Generate launch description for obstacle avoidance."""

    # =========================================================================
    # LAUNCH ARGUMENTS
    # =========================================================================

    use_sim_time_arg = DeclareLaunchArgument(
        'use_sim_time',
        default_value='true',
        description='Use simulation clock'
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

    # Obstacle Avoider Node
    obstacle_avoider_node = Node(
        package='ros2_learning_bot',
        executable='obstacle_avoider',
        name='obstacle_avoider',
        output='screen',
        parameters=[{
            'use_sim_time': LaunchConfiguration('use_sim_time'),
        }],
    )

    # Sensor Visualizer (optional)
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

    # Odometry Tracker
    odometry_tracker_node = Node(
        package='ros2_learning_bot',
        executable='odometry_tracker',
        name='odometry_tracker',
        output='screen',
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
            '║            OBSTACLE AVOIDANCE LAUNCHED                    ║\n',
            '╠══════════════════════════════════════════════════════════╣\n',
            '║  The robot will navigate while avoiding obstacles.       ║\n',
            '║                                                          ║\n',
            '║  Behavior:                                               ║\n',
            '║    - Front blocked: Turn toward clearer side             ║\n',
            '║    - Side blocked:  Turn away                            ║\n',
            '║    - All blocked:   Reverse and turn                     ║\n',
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
        visualize_arg,

        # Info
        log_info,

        # Nodes
        obstacle_avoider_node,
        sensor_visualizer_node,
        odometry_tracker_node,
    ])
