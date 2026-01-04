#!/usr/bin/env python3
"""
Keyboard Teleop Launch File
============================

This launch file starts the keyboard teleoperation node along with
the simulation visualization, allowing manual robot control.

RUN THIS LAUNCH FILE:
    ros2 launch ros2_learning_bot 02_teleop_keyboard.launch.py

NOTE: The teleop node requires a terminal for keyboard input.
      It may not work properly in some IDEs.

WHAT IT DOES:
    1. Starts keyboard_teleop node for manual control
    2. Optionally starts odometry tracker to see position

LAUNCH WITH ARGUMENTS:
    ros2 launch ros2_learning_bot 02_teleop_keyboard.launch.py \\
        linear_speed:=0.2 angular_speed:=1.0
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    """Generate launch description for keyboard teleop."""

    # =========================================================================
    # LAUNCH ARGUMENTS
    # =========================================================================

    use_sim_time_arg = DeclareLaunchArgument(
        'use_sim_time',
        default_value='true',
        description='Use simulation clock'
    )

    # Speed parameters
    linear_speed_arg = DeclareLaunchArgument(
        'linear_speed',
        default_value='0.15',
        description='Default linear velocity (m/s)'
    )

    angular_speed_arg = DeclareLaunchArgument(
        'angular_speed',
        default_value='0.5',
        description='Default angular velocity (rad/s)'
    )

    # Whether to also start odometry tracker
    track_odom_arg = DeclareLaunchArgument(
        'track_odom',
        default_value='true',
        description='Also run odometry tracker'
    )

    # =========================================================================
    # NODES
    # =========================================================================

    # Keyboard Teleop Node
    keyboard_teleop_node = Node(
        package='ros2_learning_bot',
        executable='keyboard_teleop',
        name='keyboard_teleop',
        output='screen',
        # prefix allows us to run in a new terminal if needed
        # prefix='xterm -e',  # Uncomment to run in separate terminal
        parameters=[{
            'use_sim_time': LaunchConfiguration('use_sim_time'),
        }],
    )

    # Odometry Tracker Node (optional)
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
            '║              KEYBOARD TELEOP LAUNCHED                     ║\n',
            '╠══════════════════════════════════════════════════════════╣\n',
            '║  Controls:                                                ║\n',
            '║    W/↑: Forward    S/↓: Backward                         ║\n',
            '║    A/←: Left       D/→: Right                            ║\n',
            '║    Space: Stop     Q: Quit                               ║\n',
            '║    +/-: Adjust speed                                     ║\n',
            '╚══════════════════════════════════════════════════════════╝\n',
        ]
    )

    # =========================================================================
    # LAUNCH DESCRIPTION
    # =========================================================================

    return LaunchDescription([
        # Arguments
        use_sim_time_arg,
        linear_speed_arg,
        angular_speed_arg,
        track_odom_arg,

        # Info
        log_info,

        # Nodes
        keyboard_teleop_node,
        odometry_tracker_node,
    ])
