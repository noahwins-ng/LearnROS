#!/usr/bin/env python3
"""
Visualization Launch File
==========================

This is the MAIN launch file for the ros2_learning_bot package.
It starts:
    1. Gazebo simulation with the learning arena
    2. Robot state publisher (publishes robot URDF to /robot_description)
    3. RViz2 for visualization

RUN THIS LAUNCH FILE:
    ros2 launch ros2_learning_bot visualization.launch.py

OPTIONS:
    ros2 launch ros2_learning_bot visualization.launch.py \\
        use_rviz:=true \\
        use_gazebo:=true \\
        world:=learning_arena.world

THIS IS THE FOUNDATION:
    Run this launch file FIRST, then run individual behavior nodes
    in separate terminals.

LEARNING POINT: Launch File Structure
--------------------------------------
This launch file demonstrates:
- Including other launch files
- Finding package paths
- Conditional launching
- Complex node configuration
"""

import os

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
    IncludeLaunchDescription,
    LogInfo,
)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import (
    Command,
    LaunchConfiguration,
    PathJoinSubstitution,
)
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    """Generate the main visualization launch description."""

    # =========================================================================
    # PACKAGE PATHS
    # =========================================================================
    # Get paths to package resources

    pkg_share = get_package_share_directory('ros2_learning_bot')
    pkg_gazebo_ros = get_package_share_directory('gazebo_ros')

    # Paths to configuration files
    urdf_file = os.path.join(pkg_share, 'urdf', 'learning_bot.urdf.xacro')
    rviz_config_file = os.path.join(pkg_share, 'config', 'rviz_config.rviz')
    world_file = os.path.join(pkg_share, 'worlds', 'learning_arena.world')

    # =========================================================================
    # LAUNCH ARGUMENTS
    # =========================================================================

    use_sim_time_arg = DeclareLaunchArgument(
        'use_sim_time',
        default_value='true',
        description='Use simulation (Gazebo) clock'
    )

    use_rviz_arg = DeclareLaunchArgument(
        'use_rviz',
        default_value='true',
        description='Launch RViz2 for visualization'
    )

    use_gazebo_arg = DeclareLaunchArgument(
        'use_gazebo',
        default_value='true',
        description='Launch Gazebo simulation'
    )

    world_arg = DeclareLaunchArgument(
        'world',
        default_value=world_file,
        description='Path to Gazebo world file'
    )

    # =========================================================================
    # ROBOT DESCRIPTION
    # =========================================================================
    # Process the URDF/Xacro file to get robot description

    robot_description_content = Command([
        'xacro ', urdf_file
    ])

    robot_description = {'robot_description': robot_description_content}

    # =========================================================================
    # NODES
    # =========================================================================

    # Robot State Publisher
    # Publishes robot transforms based on URDF
    robot_state_publisher_node = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        output='screen',
        parameters=[
            robot_description,
            {'use_sim_time': LaunchConfiguration('use_sim_time')},
        ],
    )

    # Joint State Publisher (for non-fixed joints)
    joint_state_publisher_node = Node(
        package='joint_state_publisher',
        executable='joint_state_publisher',
        name='joint_state_publisher',
        parameters=[{
            'use_sim_time': LaunchConfiguration('use_sim_time'),
        }],
    )

    # RViz2
    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        output='screen',
        arguments=['-d', rviz_config_file],
        condition=IfCondition(LaunchConfiguration('use_rviz')),
        parameters=[{
            'use_sim_time': LaunchConfiguration('use_sim_time'),
        }],
    )

    # =========================================================================
    # GAZEBO
    # =========================================================================

    # Include Gazebo launch file
    gazebo_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            os.path.join(pkg_gazebo_ros, 'launch', 'gazebo.launch.py')
        ]),
        launch_arguments={
            'world': LaunchConfiguration('world'),
        }.items(),
        condition=IfCondition(LaunchConfiguration('use_gazebo')),
    )

    # Spawn robot in Gazebo
    spawn_robot = Node(
        package='gazebo_ros',
        executable='spawn_entity.py',
        name='spawn_learning_bot',
        arguments=[
            '-entity', 'learning_bot',
            '-topic', 'robot_description',
            '-x', '0.0',
            '-y', '0.0',
            '-z', '0.1',
        ],
        output='screen',
        condition=IfCondition(LaunchConfiguration('use_gazebo')),
    )

    # =========================================================================
    # LOG INFO
    # =========================================================================

    log_info = LogInfo(
        msg=[
            '\n',
            '╔══════════════════════════════════════════════════════════════════╗\n',
            '║              ROS2 LEARNING BOT - VISUALIZATION                    ║\n',
            '╠══════════════════════════════════════════════════════════════════╣\n',
            '║  Simulation is starting...                                        ║\n',
            '║                                                                   ║\n',
            '║  Components:                                                      ║\n',
            '║    - Gazebo: Physics simulation                                   ║\n',
            '║    - RViz2:  Visualization                                        ║\n',
            '║    - Robot:  learning_bot differential drive robot                ║\n',
            '║                                                                   ║\n',
            '║  Next steps:                                                      ║\n',
            '║    1. Wait for Gazebo and RViz to fully load                      ║\n',
            '║    2. In a new terminal, run a behavior node:                     ║\n',
            '║       ros2 run ros2_learning_bot keyboard_teleop                  ║\n',
            '║       ros2 run ros2_learning_bot obstacle_avoider                 ║\n',
            '║                                                                   ║\n',
            '║  Useful commands:                                                 ║\n',
            '║    ros2 topic list      - See available topics                    ║\n',
            '║    ros2 node list       - See running nodes                       ║\n',
            '║    ros2 topic echo /odom - See odometry data                      ║\n',
            '╚══════════════════════════════════════════════════════════════════╝\n',
        ]
    )

    # =========================================================================
    # LAUNCH DESCRIPTION
    # =========================================================================

    return LaunchDescription([
        # Arguments
        use_sim_time_arg,
        use_rviz_arg,
        use_gazebo_arg,
        world_arg,

        # Info
        log_info,

        # Core nodes
        robot_state_publisher_node,
        joint_state_publisher_node,

        # Gazebo
        gazebo_launch,
        spawn_robot,

        # RViz
        rviz_node,
    ])
