# Troubleshooting Guide

Common issues and their solutions for the ROS2 Learning Bot package.

---

## Table of Contents
1. [Build Errors](#build-errors)
2. [Runtime Errors](#runtime-errors)
3. [Gazebo Issues](#gazebo-issues)
4. [RViz Issues](#rviz-issues)
5. [Topic/Node Issues](#topicnode-issues)
6. [Simulation Issues](#simulation-issues)
7. [Debugging Commands](#debugging-commands)

---

## Build Errors

### Error: "Package not found"
```
CMake Error at ... could not find a package configuration file provided by "ros2_learning_bot"
```

**Solution**:
```bash
# Make sure you're in the workspace root
cd ~/ros2_ws

# Source ROS2 first
source /opt/ros/humble/setup.bash

# Rebuild
colcon build --packages-select ros2_learning_bot
```

---

### Error: "Could not import rclpy"
```
ModuleNotFoundError: No module named 'rclpy'
```

**Solution**:
```bash
# Source ROS2 setup
source /opt/ros/humble/setup.bash

# Then source your workspace
source ~/ros2_ws/install/setup.bash
```

Add to `~/.bashrc`:
```bash
source /opt/ros/humble/setup.bash
source ~/ros2_ws/install/setup.bash
```

---

### Error: "Entry point not found"
```
No executable found for 'ros2_learning_bot' 'hello_publisher'
```

**Solution**:
1. Check `setup.py` has the entry point defined
2. Rebuild the package:
```bash
cd ~/ros2_ws
colcon build --packages-select ros2_learning_bot
source install/setup.bash
```

---

### Error: "setup.py: No module named 'setuptools'"
```
ImportError: No module named 'setuptools'
```

**Solution**:
```bash
pip3 install setuptools
```

---

## Runtime Errors

### Error: "Unable to connect to ROS master"
```
Could not contact ROS master
```

**Note**: ROS2 doesn't have a master! This error suggests mixing ROS1 and ROS2.

**Solution**:
- Make sure you're using ROS2 commands (`ros2 run`, not `rosrun`)
- Check you've sourced the correct setup file

---

### Error: "Clock is not available"
```
RuntimeError: Clock is not available
```

**Solution**:
If using simulation, ensure Gazebo is publishing `/clock`:
```bash
# Check if clock is being published
ros2 topic list | grep clock

# Make sure use_sim_time is set
ros2 param get /node_name use_sim_time
```

---

### Error: "Transform not available"
```
Could not transform from 'base_link' to 'odom'
```

**Solution**:
1. Make sure robot_state_publisher is running
2. Check if transforms are being published:
```bash
ros2 run tf2_ros tf2_echo odom base_link
```

---

### Error: "Topic does not exist"
```
Topic '/scan' does not exist
```

**Solution**:
1. Check available topics:
```bash
ros2 topic list
```

2. Make sure the simulation is running:
```bash
ros2 launch ros2_learning_bot visualization.launch.py
```

---

## Gazebo Issues

### Gazebo crashes on startup
```
[gzserver] Segmentation fault (core dumped)
```

**Solution**:
```bash
# Kill any stuck processes
killall gzserver gzclient

# Clear Gazebo cache
rm -rf ~/.gazebo/models/*

# Try starting with verbose output
gazebo --verbose
```

---

### Gazebo starts but no robot appears
**Solutions**:
1. Wait longer - spawning can take time
2. Check spawn_entity output for errors
3. Verify URDF is valid:
```bash
# Check URDF syntax
check_urdf <(xacro ~/ros2_ws/src/ros2_learning_bot/urdf/learning_bot.urdf.xacro)
```

---

### Robot falls through ground
**Solution**:
Make sure the collision geometry in URDF is correct. Check:
1. Wheel collision spheres/cylinders are properly sized
2. Base collision box is at correct height
3. Inertia values are reasonable

---

### Gazebo is very slow
**Solutions**:
1. Reduce visual quality:
   - Window → Rendering → Lower quality
2. Disable shadows
3. Close other resource-heavy applications
4. Try running headless:
```bash
gzserver --verbose learning_arena.world
```

---

### Model textures not loading
```
Unable to find texture file
```

**Solution**:
```bash
# Add Gazebo model path
export GAZEBO_MODEL_PATH=$GAZEBO_MODEL_PATH:~/ros2_ws/src/ros2_learning_bot/models
```

---

## RViz Issues

### RViz shows "No transform" for displays
```
No transform from [base_link] to [odom]
```

**Solution**:
1. Check Fixed Frame is set to "odom" (not "map")
2. Ensure robot_state_publisher is running:
```bash
ros2 node list | grep robot_state_publisher
```

---

### Robot model not appearing in RViz
**Solutions**:
1. Check RobotModel display is enabled
2. Set Description Topic to `/robot_description`
3. Verify URDF is being published:
```bash
ros2 topic echo /robot_description --once
```

---

### LaserScan not visible
**Solutions**:
1. Add LaserScan display in RViz
2. Set topic to `/scan`
3. Increase point size for visibility
4. Check scan data is publishing:
```bash
ros2 topic hz /scan
```

---

### RViz config not loading
**Solution**:
```bash
# Load config manually
rviz2 -d ~/ros2_ws/src/ros2_learning_bot/config/rviz_config.rviz
```

---

## Topic/Node Issues

### No messages on topic
**Diagnostic steps**:
```bash
# 1. Check if topic exists
ros2 topic list

# 2. Check if messages are being published
ros2 topic hz /topic_name

# 3. Check topic info
ros2 topic info /topic_name

# 4. Try echoing (Ctrl+C to stop)
ros2 topic echo /topic_name
```

---

### Wrong message type on topic
```
Type mismatch: expected geometry_msgs/msg/Twist
```

**Solution**:
Check both publisher and subscriber use the same message type:
```bash
# See topic's message type
ros2 topic info /cmd_vel
```

---

### Node not responding
**Diagnostic steps**:
```bash
# 1. Check if node is running
ros2 node list

# 2. Check node's subscriptions/publications
ros2 node info /node_name

# 3. Check for error messages in the terminal where node was started
```

---

## Simulation Issues

### Robot doesn't move when publishing to /cmd_vel
**Solutions**:
1. Check diff_drive plugin is loaded (see URDF)
2. Verify /cmd_vel topic name matches:
```bash
ros2 topic list | grep cmd_vel
```
3. Check wheel joints are correct in plugin config

---

### Robot drifts when it should be stopped
**Solutions**:
1. Reduce physics timestep in world file
2. Increase friction on wheels (mu1, mu2 in URDF)
3. Add damping to wheel joints

---

### Laser scan shows wrong data
**Solutions**:
1. Check lidar_link frame orientation
2. Verify angle_min/angle_max in sensor config
3. Visualize in RViz to see what's happening

---

### Odometry is inaccurate
**Note**: Some drift is normal! Odometry is always an estimate.

**To minimize drift**:
1. Reduce simulation speed if needed
2. Check wheel radius/separation match URDF
3. Verify physics engine settings

---

## Debugging Commands

### Check System Health
```bash
# List all nodes
ros2 node list

# List all topics
ros2 topic list

# Check specific topic frequency
ros2 topic hz /scan

# See all transforms
ros2 run tf2_tools view_frames
```

### Message Debugging
```bash
# Echo a topic
ros2 topic echo /odom

# See message type
ros2 topic info /cmd_vel

# Show message definition
ros2 interface show geometry_msgs/msg/Twist
```

### Parameter Debugging
```bash
# List all parameters for a node
ros2 param list /wall_follower

# Get a parameter value
ros2 param get /wall_follower wall_distance

# Set a parameter
ros2 param set /wall_follower wall_distance 0.4
```

### Process Debugging
```bash
# Find ROS2 processes
ps aux | grep ros

# Kill stuck Gazebo
killall gzserver gzclient

# Kill all ROS2 nodes (careful!)
pkill -f "ros2"
```

### Logs
```bash
# View recent logs
ros2 run ros2_logging_demo view_logs

# Enable debug logging for a node
ros2 run package node --ros-args --log-level debug
```

---

## Still Stuck?

1. **Search the error message** online
2. **Check ROS2 documentation**: https://docs.ros.org/en/humble/
3. **Ask on ROS Answers**: https://answers.ros.org/
4. **Check GitHub issues** for similar problems

When asking for help, include:
- Exact error message
- ROS2 version (`ros2 --version`)
- Ubuntu version (`lsb_release -a`)
- Steps to reproduce
- What you've already tried
