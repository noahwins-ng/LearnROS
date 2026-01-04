# ROS2 Concepts Guide

A beginner-friendly explanation of core ROS2 concepts.

## Table of Contents
1. [What is ROS2?](#what-is-ros2)
2. [Nodes](#nodes)
3. [Topics](#topics)
4. [Publishers and Subscribers](#publishers-and-subscribers)
5. [Messages](#messages)
6. [Services](#services-brief)
7. [Actions](#actions-brief)
8. [Parameters](#parameters)
9. [Launch Files](#launch-files)
10. [Coordinate Frames (TF)](#coordinate-frames-tf)
11. [Command Line Tools](#command-line-tools)
12. [Glossary](#glossary)

---

## What is ROS2?

ROS2 (Robot Operating System 2) is a framework for building robot software. It provides:

- **Communication infrastructure**: Ways for different parts of your robot to talk to each other
- **Standard interfaces**: Common message formats so different packages work together
- **Tools**: Visualization, debugging, and development utilities
- **Ecosystem**: Thousands of reusable packages

### Why ROS2 over ROS1?
- Better real-time support
- Multi-robot support
- Security features
- No single point of failure
- Works on embedded systems

---

## Nodes

A **node** is a process that performs computation. Think of nodes as workers, each doing one job.

```
┌──────────────┐   ┌──────────────┐   ┌──────────────┐
│  Camera Node │   │  LIDAR Node  │   │  Motor Node  │
│  (reads cam) │   │ (reads scan) │   │(controls mtrs)│
└──────────────┘   └──────────────┘   └──────────────┘
```

### Creating a Node (Python)
```python
import rclpy
from rclpy.node import Node

class MyNode(Node):
    def __init__(self):
        super().__init__('my_node_name')
        self.get_logger().info('Hello from my node!')

def main():
    rclpy.init()
    node = MyNode()
    rclpy.spin(node)
    rclpy.shutdown()
```

### Key Commands
```bash
# List all running nodes
ros2 node list

# Get info about a node
ros2 node info /my_node_name
```

---

## Topics

A **topic** is a named channel for messages. Nodes send and receive data through topics.

```
┌────────────┐                      ┌────────────┐
│  Camera    │ ─── /camera/image ──▶│  Display   │
│   Node     │                      │    Node    │
└────────────┘                      └────────────┘
```

### Characteristics
- **Unidirectional**: Data flows one way
- **Anonymous**: Publishers don't know who subscribes
- **Many-to-many**: Multiple publishers and subscribers allowed
- **Asynchronous**: No waiting for response

### Key Commands
```bash
# List all topics
ros2 topic list

# See topic info
ros2 topic info /scan

# Echo messages on a topic
ros2 topic echo /odom

# Publish a message manually
ros2 topic pub /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.1}}"
```

---

## Publishers and Subscribers

### Publisher
Sends messages to a topic.

```python
class Publisher(Node):
    def __init__(self):
        super().__init__('publisher')

        # Create publisher
        self.pub = self.create_publisher(
            String,        # Message type
            '/chatter',    # Topic name
            10             # Queue size
        )

        # Create timer to publish periodically
        self.timer = self.create_timer(1.0, self.publish_message)

    def publish_message(self):
        msg = String()
        msg.data = 'Hello!'
        self.pub.publish(msg)
```

### Subscriber
Receives messages from a topic.

```python
class Subscriber(Node):
    def __init__(self):
        super().__init__('subscriber')

        # Create subscription
        self.sub = self.create_subscription(
            String,              # Message type
            '/chatter',          # Topic name
            self.callback,       # Function to call
            10                   # Queue size
        )

    def callback(self, msg):
        self.get_logger().info(f'Received: {msg.data}')
```

### Data Flow Diagram
```
┌─────────────┐        /topic         ┌─────────────┐
│  Publisher  │ ─────────────────────▶│  Subscriber │
│             │    String message     │  (callback) │
└─────────────┘                       └─────────────┘
```

---

## Messages

Messages define the structure of data sent between nodes.

### Standard Message Types

| Package | Message | Contents |
|---------|---------|----------|
| std_msgs | String | data (string) |
| std_msgs | Int32 | data (integer) |
| geometry_msgs | Twist | linear, angular velocity |
| sensor_msgs | LaserScan | ranges, angles |
| nav_msgs | Odometry | pose, twist |

### Twist Message (for /cmd_vel)
```
geometry_msgs/Twist
├── linear
│   ├── x (forward/backward)
│   ├── y (left/right strafe)
│   └── z (up/down)
└── angular
    ├── x (roll rate)
    ├── y (pitch rate)
    └── z (yaw rate - turn left/right)
```

### LaserScan Message
```
sensor_msgs/LaserScan
├── header
│   ├── stamp (timestamp)
│   └── frame_id
├── angle_min (start angle)
├── angle_max (end angle)
├── angle_increment (angle between readings)
├── range_min (minimum valid range)
├── range_max (maximum valid range)
└── ranges[] (array of distances)
```

### Key Commands
```bash
# See message structure
ros2 interface show geometry_msgs/msg/Twist

# List all available message types
ros2 interface list
```

---

## Services (Brief)

Services are for **request/response** communication (like a function call).

```
┌────────┐  Request   ┌────────┐
│ Client │ ──────────▶│ Server │
│        │◀────────── │        │
└────────┘  Response  └────────┘
```

Unlike topics:
- **Synchronous**: Client waits for response
- **One-to-one**: One server per service
- **Bidirectional**: Request goes in, response comes back

### Example Use Cases
- Taking a photo (request: "take photo", response: image)
- Resetting odometry (request: "reset", response: "done")

---

## Actions (Brief)

Actions are for **long-running tasks** with feedback.

```
┌────────┐   Goal    ┌────────┐
│ Client │ ────────▶│ Server │
│        │◀──────── │        │
│        │ Feedback │        │
│        │◀──────── │        │
│        │  Result  │        │
└────────┘          └────────┘
```

Features:
- **Goal**: What to do
- **Feedback**: Progress updates
- **Result**: Final outcome
- **Cancelable**: Can stop mid-task

### Example Use Cases
- Navigate to a position (goal: target pose, feedback: current progress)
- Arm movement (goal: joint positions, feedback: current positions)

---

## Parameters

Parameters are node configuration values that can be changed at runtime.

### Declaring Parameters
```python
class MyNode(Node):
    def __init__(self):
        super().__init__('my_node')

        # Declare with default value
        self.declare_parameter('speed', 0.5)

        # Get parameter value
        speed = self.get_parameter('speed').value
```

### Setting Parameters
```bash
# From command line when starting node
ros2 run package node --ros-args -p speed:=0.8

# At runtime
ros2 param set /my_node speed 0.8

# From launch file
parameters=[{'speed': 0.8}]
```

### Key Commands
```bash
# List parameters for a node
ros2 param list /my_node

# Get parameter value
ros2 param get /my_node speed

# Set parameter value
ros2 param set /my_node speed 1.0
```

---

## Launch Files

Launch files start multiple nodes with configuration.

### Basic Launch File
```python
from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    return LaunchDescription([
        Node(
            package='ros2_learning_bot',
            executable='hello_publisher',
            name='publisher',
            output='screen',
        ),
        Node(
            package='ros2_learning_bot',
            executable='hello_subscriber',
            name='subscriber',
            output='screen',
        ),
    ])
```

### Running Launch Files
```bash
# Run a launch file
ros2 launch ros2_learning_bot visualization.launch.py

# With arguments
ros2 launch ros2_learning_bot visualization.launch.py use_rviz:=false
```

---

## Coordinate Frames (TF)

TF manages coordinate transformations between frames.

```
          world
            │
          odom ◀─── Odometry tracks position relative to start
            │
      base_footprint ◀─── Robot's ground projection
            │
        base_link ◀─── Robot body center
         /    \
   lidar_link  camera_link ◀─── Sensor positions
```

### Why TF Matters
- Sensors report data in their own frames
- To use data together, we need transforms
- TF handles the math automatically

### Key Commands
```bash
# View TF tree
ros2 run tf2_tools view_frames

# Echo transform between frames
ros2 run tf2_ros tf2_echo base_link lidar_link
```

---

## Command Line Tools

### Essential Commands

| Command | Description |
|---------|-------------|
| `ros2 node list` | List running nodes |
| `ros2 topic list` | List available topics |
| `ros2 topic echo /topic` | Print messages |
| `ros2 topic pub /topic Type "{data}"` | Publish a message |
| `ros2 param list /node` | List node parameters |
| `ros2 param set /node param value` | Set parameter |
| `ros2 run pkg node` | Run a node |
| `ros2 launch pkg file.launch.py` | Run launch file |

### Visualization Tools
```bash
# Node graph visualization
ros2 run rqt_graph rqt_graph

# Real-time plotting
ros2 run rqt_plot rqt_plot

# General ROS GUI
ros2 run rqt_gui rqt_gui
```

---

## Glossary

| Term | Definition |
|------|------------|
| **Node** | A process that performs computation |
| **Topic** | A named channel for messages |
| **Publisher** | Sends messages to a topic |
| **Subscriber** | Receives messages from a topic |
| **Message** | Data structure sent between nodes |
| **Service** | Request/response communication |
| **Action** | Long-running task with feedback |
| **Parameter** | Configurable node value |
| **Launch File** | Script to start multiple nodes |
| **Frame** | A coordinate system |
| **TF** | Transform library for coordinate frames |
| **URDF** | Unified Robot Description Format |
| **QoS** | Quality of Service settings |
| **Callback** | Function called when event occurs |
| **Spin** | Keep node running, process callbacks |
| **Colcon** | Build tool for ROS2 |
| **Workspace** | Directory structure for ROS2 packages |

---

## Next Steps

1. Complete the exercises in [EXERCISES.md](EXERCISES.md)
2. Read the node source code (heavily commented!)
3. Try modifying parameters and observing behavior
4. Create your own simple nodes
5. Combine modules for complex behaviors
