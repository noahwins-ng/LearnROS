# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

## Build & Run Commands

```bash
# Build the package (from workspace root ~/ros2_ws)
cd ~/ros2_ws && colcon build --packages-select ros2_learning_bot

# Source after building
source ~/ros2_ws/install/setup.bash

# Start simulation (Gazebo + RViz)
ros2 launch ros2_learning_bot visualization.launch.py

# Run individual nodes
ros2 run ros2_learning_bot <node_name>
# Available nodes: hello_publisher, hello_subscriber, talker_listener,
# simple_mover, square_path, keyboard_teleop, laser_scan_reader,
# odometry_tracker, sensor_visualizer, wall_follower, obstacle_avoider, go_to_goal

# Run with parameters
ros2 run ros2_learning_bot go_to_goal --ros-args -p goal_x:=2.0 -p goal_y:=1.0

# Kill stuck simulation
killall gzserver gzclient
```

## Architecture

This is a **ROS2 Humble Python package** for teaching robotics fundamentals. It simulates a differential drive robot (TurtleBot3-style) in Gazebo.

### Module Structure

The code is organized into progressive learning modules:

- **01_basics/**: Publisher/subscriber fundamentals (`String` messages on `/chatter`)
- **02_robot_control/**: Velocity commands (`Twist` messages on `/cmd_vel`)
- **03_sensors/**: Reading `LaserScan` from `/scan`, `Odometry` from `/odom`
- **04_behaviors/**: Autonomous behaviors combining sensors + control

### Shared Utilities (`utils/`)

- **helpers.py**: `quaternion_to_euler()`, `normalize_angle()`, `distance_2d()`, `clamp()`
- **robot_state.py**: `RobotState` dataclass that wraps odometry processing

### Key Topics

| Topic | Type | Purpose |
|-------|------|---------|
| `/cmd_vel` | `geometry_msgs/Twist` | Robot velocity commands |
| `/odom` | `nav_msgs/Odometry` | Robot position/velocity |
| `/scan` | `sensor_msgs/LaserScan` | LIDAR data (360°) |
| `/visualization_marker_array` | `visualization_msgs/MarkerArray` | RViz markers |

### Robot Model

- **URDF**: `urdf/learning_bot.urdf.xacro` - Differential drive with LIDAR + camera
- **World**: `worlds/learning_arena.world` - 10x10m arena with obstacles
- Gazebo plugins handle `/cmd_vel` → wheel motion and publish `/odom`, `/scan`

## Code Style

This package prioritizes **educational clarity**:
- Every function has docstrings with `Args`, `Returns`, and usage examples
- "LEARNING POINT" comment blocks explain ROS2 concepts
- Named constants instead of magic numbers
- State machines use explicit string states (e.g., `STATE_FOLLOW_WALL = 'follow_wall'`)

## Adding New Nodes

1. Create Python file in appropriate module directory
2. Add entry point in `setup.py` under `console_scripts`
3. Rebuild: `colcon build --packages-select ros2_learning_bot`

## Dependencies

Requires: `rclpy`, `std_msgs`, `geometry_msgs`, `sensor_msgs`, `nav_msgs`, `visualization_msgs`, `tf2_ros`, `gazebo_ros`, `xacro`, `rviz2`
