"""
ROS2 Learning Bot - Setup Script
================================

This setup.py configures the ros2_learning_bot package for installation
with colcon build. It defines:
- Package metadata
- Entry points (executable nodes)
- Data files (launch files, configs, etc.)

To build this package:
    cd ~/ros2_ws
    colcon build --packages-select ros2_learning_bot
    source install/setup.bash
"""

import os
from glob import glob
from setuptools import setup, find_packages

# Package name must match the directory name and package.xml
PACKAGE_NAME = 'ros2_learning_bot'

setup(
    # ==========================================================================
    # Package Metadata
    # ==========================================================================
    name=PACKAGE_NAME,
    version='1.0.0',
    maintainer='ROS2 Learning Bot Contributors',
    maintainer_email='learning@ros2bot.dev',
    description='A beginner-friendly ROS2 package for learning robotics fundamentals',
    license='Apache-2.0',

    # ==========================================================================
    # Python Package Discovery
    # ==========================================================================
    # find_packages() automatically discovers all Python packages
    # (directories with __init__.py files)
    packages=find_packages(exclude=['test']),

    # ==========================================================================
    # Data Files
    # ==========================================================================
    # These files are installed to the share directory of the package
    # Format: (install_path, [list of files])
    data_files=[
        # Package marker for ament
        ('share/ament_index/resource_index/packages',
            ['resource/' + PACKAGE_NAME]),
        # Package.xml for ROS2 package discovery
        ('share/' + PACKAGE_NAME, ['package.xml']),
        # Launch files
        ('share/' + PACKAGE_NAME + '/launch', glob('launch/*.launch.py')),
        # Configuration files
        ('share/' + PACKAGE_NAME + '/config', glob('config/*')),
        # URDF/Xacro robot description files
        ('share/' + PACKAGE_NAME + '/urdf', glob('urdf/*')),
        # Gazebo world files
        ('share/' + PACKAGE_NAME + '/worlds', glob('worlds/*')),
    ],

    # ==========================================================================
    # Package Requirements
    # ==========================================================================
    install_requires=['setuptools'],
    zip_safe=True,

    # ==========================================================================
    # Entry Points - Executable Nodes
    # ==========================================================================
    # Each entry point creates an executable that can be run with:
    #   ros2 run ros2_learning_bot <node_name>
    #
    # Format: 'executable_name = package.module:main_function'
    entry_points={
        'console_scripts': [
            # ===== Module 1: Basics =====
            # Learn ROS2 publish/subscribe fundamentals
            'hello_publisher = ros2_learning_bot.01_basics.hello_publisher:main',
            'hello_subscriber = ros2_learning_bot.01_basics.hello_subscriber:main',
            'talker_listener = ros2_learning_bot.01_basics.talker_listener:main',

            # ===== Module 2: Robot Control =====
            # Learn to send velocity commands to move the robot
            'simple_mover = ros2_learning_bot.02_robot_control.simple_mover:main',
            'square_path = ros2_learning_bot.02_robot_control.square_path:main',
            'keyboard_teleop = ros2_learning_bot.02_robot_control.keyboard_teleop:main',

            # ===== Module 3: Sensors =====
            # Learn to read and process sensor data
            'laser_scan_reader = ros2_learning_bot.03_sensors.laser_scan_reader:main',
            'odometry_tracker = ros2_learning_bot.03_sensors.odometry_tracker:main',
            'sensor_visualizer = ros2_learning_bot.03_sensors.sensor_visualizer:main',

            # ===== Module 4: Behaviors =====
            # Learn to implement autonomous robot behaviors
            'wall_follower = ros2_learning_bot.04_behaviors.wall_follower:main',
            'obstacle_avoider = ros2_learning_bot.04_behaviors.obstacle_avoider:main',
            'go_to_goal = ros2_learning_bot.04_behaviors.go_to_goal:main',
        ],
    },

    # ==========================================================================
    # Testing Configuration
    # ==========================================================================
    tests_require=['pytest'],
)
