#!/usr/bin/env python3
"""
Simple Publisher Launch File
=============================

This launch file starts the hello_publisher and hello_subscriber nodes
to demonstrate basic ROS2 publish/subscribe communication.

LEARNING OBJECTIVES:
- Understand ROS2 launch file structure
- Learn how to start multiple nodes
- See node namespacing and remapping

RUN THIS LAUNCH FILE:
    ros2 launch ros2_learning_bot 01_simple_publisher.launch.py

WHAT IT DOES:
    1. Starts hello_publisher node (publishes to /chatter)
    2. Starts hello_subscriber node (subscribes to /chatter)
    3. Messages flow: publisher -> /chatter -> subscriber

LAUNCH FILE CONCEPTS:
    - LaunchDescription: Container for all launch actions
    - Node: Starts a single ROS2 node
    - DeclareLaunchArgument: Defines configurable parameters
    - LaunchConfiguration: Retrieves argument values
"""

# =============================================================================
# IMPORTS
# =============================================================================
# launch is the core ROS2 launch library
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo
from launch.substitutions import LaunchConfiguration

# launch_ros provides ROS-specific launch actions
from launch_ros.actions import Node


def generate_launch_description():
    """
    Generate the launch description.

    LEARNING POINT: Launch Files in ROS2
    -------------------------------------
    Unlike ROS1 (XML format), ROS2 uses Python for launch files.
    This gives you full programming power:
    - Conditional logic
    - Loops
    - File operations
    - Complex parameter setup

    Every launch file must have a function called
    generate_launch_description() that returns a LaunchDescription.

    Returns:
        LaunchDescription containing all nodes and actions to launch
    """

    # =========================================================================
    # LAUNCH ARGUMENTS
    # =========================================================================
    # These allow users to customize the launch from the command line:
    #   ros2 launch ... use_sim_time:=true

    # Declare a launch argument for simulation time
    # In simulation, we use Gazebo's clock instead of real time
    use_sim_time_arg = DeclareLaunchArgument(
        'use_sim_time',
        default_value='false',
        description='Use simulation (Gazebo) clock if true'
    )

    # =========================================================================
    # NODES
    # =========================================================================
    # Each Node() action starts one ROS2 node

    # Hello Publisher Node
    # This publishes "Hello ROS2!" messages to /chatter
    hello_publisher_node = Node(
        # Package containing the node
        package='ros2_learning_bot',

        # Executable name (defined in setup.py entry_points)
        executable='hello_publisher',

        # Node name (overrides the name in code if specified)
        name='hello_publisher',

        # Output destination: 'screen' shows in terminal, 'log' goes to file
        output='screen',

        # Parameters to pass to the node
        parameters=[{
            'use_sim_time': LaunchConfiguration('use_sim_time'),
        }],
    )

    # Hello Subscriber Node
    # This subscribes to /chatter and prints messages
    hello_subscriber_node = Node(
        package='ros2_learning_bot',
        executable='hello_subscriber',
        name='hello_subscriber',
        output='screen',
        parameters=[{
            'use_sim_time': LaunchConfiguration('use_sim_time'),
        }],
    )

    # =========================================================================
    # LOG INFO
    # =========================================================================
    # Print helpful information when launching

    log_info = LogInfo(
        msg="Starting hello_publisher and hello_subscriber nodes..."
    )

    # =========================================================================
    # LAUNCH DESCRIPTION
    # =========================================================================
    # Combine all actions into the launch description

    return LaunchDescription([
        # First, declare arguments
        use_sim_time_arg,

        # Then, log info
        log_info,

        # Finally, start nodes
        hello_publisher_node,
        hello_subscriber_node,
    ])


# =============================================================================
# LEARNING EXERCISES
# =============================================================================
"""
EXERCISE 1: Add Topic Remapping
-------------------------------
You can remap topics so nodes communicate on different topic names.

Add this to a Node():
    remappings=[
        ('/chatter', '/my_custom_topic'),
    ],

EXERCISE 2: Add Namespace
-------------------------
Namespaces prefix all topics for a node.

Add this to a Node():
    namespace='my_robot',

Now /chatter becomes /my_robot/chatter

EXERCISE 3: Launch Arguments
----------------------------
Add a custom launch argument:

    my_arg = DeclareLaunchArgument(
        'my_parameter',
        default_value='hello',
        description='A custom parameter'
    )

Use it in a node:
    parameters=[{
        'message': LaunchConfiguration('my_parameter'),
    }],

Run with:
    ros2 launch ... my_parameter:='custom_value'
"""
