# ROS2 Learning Bot

A beginner-friendly ROS2 Humble package for learning robotics fundamentals through hands-on examples.

## Overview

This package provides a complete learning environment for understanding ROS2 concepts:

- **Module 1**: ROS2 Basics (publishers, subscribers, topics)
- **Module 2**: Robot Control (velocity commands, movement patterns)
- **Module 3**: Sensors (laser scanner, odometry)
- **Module 4**: Autonomous Behaviors (wall following, obstacle avoidance)

## Prerequisites

### System Requirements
- Ubuntu 22.04 (recommended) or compatible Linux
- ROS2 Humble Hawksbill
- Gazebo Classic (11.x)
- Python 3.10+

### ROS2 Packages
```bash
sudo apt install ros-humble-gazebo-ros-pkgs
sudo apt install ros-humble-robot-state-publisher
sudo apt install ros-humble-joint-state-publisher
sudo apt install ros-humble-xacro
sudo apt install ros-humble-rviz2
```

## Installation

### 1. Create a ROS2 Workspace (if you don't have one)
```bash
mkdir -p ~/ros2_ws/src
cd ~/ros2_ws/src
```

### 2. Clone This Package
```bash
# If from git:
git clone <repository_url> ros2_learning_bot

# Or copy the package folder to ~/ros2_ws/src/
```

### 3. Build the Package
```bash
cd ~/ros2_ws
colcon build --packages-select ros2_learning_bot
```

### 4. Source the Workspace
```bash
source ~/ros2_ws/install/setup.bash

# Add to ~/.bashrc for automatic sourcing:
echo "source ~/ros2_ws/install/setup.bash" >> ~/.bashrc
```

## Quick Start

### Step 1: Start the Simulation
```bash
ros2 launch ros2_learning_bot visualization.launch.py
```
Wait for Gazebo and RViz to fully load.

### Step 2: Run a Behavior (in a new terminal)
```bash
# Manual control:
ros2 run ros2_learning_bot keyboard_teleop

# Or autonomous obstacle avoidance:
ros2 run ros2_learning_bot obstacle_avoider
```

### Step 3: Explore!
```bash
# See available topics:
ros2 topic list

# See available nodes:
ros2 node list

# Watch messages on a topic:
ros2 topic echo /odom
```

## Package Structure

```
ros2_learning_bot/
├── ros2_learning_bot/          # Python source code
│   ├── 01_basics/              # Module 1: ROS2 fundamentals
│   ├── 02_robot_control/       # Module 2: Movement commands
│   ├── 03_sensors/             # Module 3: Sensor processing
│   ├── 04_behaviors/           # Module 4: Autonomous behaviors
│   └── utils/                  # Shared utilities
├── launch/                     # Launch files
├── config/                     # Configuration files
├── urdf/                       # Robot model
├── worlds/                     # Gazebo worlds
└── docs/                       # Documentation
```

## Learning Modules

### Module 1: Basics
Learn ROS2 communication fundamentals.

| Node | Description | Run Command |
|------|-------------|-------------|
| hello_publisher | Your first publisher | `ros2 run ros2_learning_bot hello_publisher` |
| hello_subscriber | Your first subscriber | `ros2 run ros2_learning_bot hello_subscriber` |
| talker_listener | Combined pub/sub | `ros2 run ros2_learning_bot talker_listener` |

### Module 2: Robot Control
Learn to move the robot.

| Node | Description | Run Command |
|------|-------------|-------------|
| simple_mover | Basic movements | `ros2 run ros2_learning_bot simple_mover` |
| square_path | Drive in patterns | `ros2 run ros2_learning_bot square_path` |
| keyboard_teleop | Manual control | `ros2 run ros2_learning_bot keyboard_teleop` |

### Module 3: Sensors
Learn to read sensor data.

| Node | Description | Run Command |
|------|-------------|-------------|
| laser_scan_reader | Process LIDAR | `ros2 run ros2_learning_bot laser_scan_reader` |
| odometry_tracker | Track position | `ros2 run ros2_learning_bot odometry_tracker` |
| sensor_visualizer | RViz markers | `ros2 run ros2_learning_bot sensor_visualizer` |

### Module 4: Behaviors
Learn autonomous navigation.

| Node | Description | Run Command |
|------|-------------|-------------|
| wall_follower | Follow walls | `ros2 run ros2_learning_bot wall_follower` |
| obstacle_avoider | Avoid obstacles | `ros2 run ros2_learning_bot obstacle_avoider` |
| go_to_goal | Navigate to coordinates | `ros2 run ros2_learning_bot go_to_goal` |

## Launch Files

| Launch File | Description |
|-------------|-------------|
| `visualization.launch.py` | Start Gazebo + RViz (main launch file) |
| `01_simple_publisher.launch.py` | Basic pub/sub demo |
| `02_teleop_keyboard.launch.py` | Manual control setup |
| `03_wall_follower.launch.py` | Wall following behavior |
| `04_obstacle_avoidance.launch.py` | Obstacle avoidance behavior |

## Useful ROS2 Commands

```bash
# List all topics
ros2 topic list

# See topic info
ros2 topic info /cmd_vel

# Echo topic messages
ros2 topic echo /scan

# List all nodes
ros2 node list

# See node info
ros2 node info /wall_follower

# Visualize node connections
ros2 run rqt_graph rqt_graph

# Set parameters at runtime
ros2 param set /wall_follower wall_distance 0.4
```

## Recommended Learning Path

1. **Week 1**: Module 1 (Basics)
   - Run hello_publisher and hello_subscriber
   - Understand publish/subscribe pattern
   - Complete Module 1 exercises

2. **Week 2**: Module 2 (Control)
   - Use keyboard_teleop to drive the robot
   - Run simple_mover and square_path
   - Modify movement patterns

3. **Week 3**: Module 3 (Sensors)
   - Run laser_scan_reader and watch output
   - Run odometry_tracker and drive around
   - Visualize data with sensor_visualizer

4. **Week 4**: Module 4 (Behaviors)
   - Run obstacle_avoider and observe
   - Try wall_follower behavior
   - Use go_to_goal with different targets

5. **Week 5**: Final Project
   - Combine behaviors (e.g., go_to_goal + obstacle_avoider)
   - Create your own behavior node
   - Complete challenge exercises

## Troubleshooting

See [docs/TROUBLESHOOTING.md](docs/TROUBLESHOOTING.md) for common issues.

Quick fixes:
```bash
# Rebuild after changes:
cd ~/ros2_ws && colcon build --packages-select ros2_learning_bot

# Source again after rebuild:
source ~/ros2_ws/install/setup.bash

# Kill stuck Gazebo:
killall gzserver gzclient

# Reset robot position:
# In Gazebo: Edit → Reset Model Poses
```

## Additional Resources

- [ROS2 Humble Documentation](https://docs.ros.org/en/humble/)
- [Gazebo Documentation](http://gazebosim.org/tutorials)
- [URDF Tutorial](https://docs.ros.org/en/humble/Tutorials/Intermediate/URDF/URDF-Main.html)

## License

Apache 2.0

## Contributing

Contributions welcome! Please read the code comments and maintain the educational focus.
