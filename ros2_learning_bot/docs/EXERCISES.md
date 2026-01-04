# ROS2 Learning Bot Exercises

Hands-on practice tasks organized by module. Complete these in order for the best learning experience.

---

## Module 1: Basics

### Exercise 1.1: Modify the Publisher
**Goal**: Change what the publisher says and how often.

**Tasks**:
1. Open `01_basics/hello_publisher.py`
2. Change the message to include your name
3. Change the publishing rate from 1 Hz to 2 Hz
4. Add a counter that resets every 10 messages

**Verification**:
```bash
ros2 topic echo /chatter
# Should see your custom message at 2 Hz
```

**Hints**:
- Publishing rate is controlled by the timer period
- 2 Hz = 0.5 second period
- Use modulo (`%`) operator for counter reset

---

### Exercise 1.2: Message Counter
**Goal**: Count messages in the subscriber.

**Tasks**:
1. Open `01_basics/hello_subscriber.py`
2. Add a counter that tracks total messages received
3. Print the count with each message
4. Print "Milestone!" every 10th message

**Verification**:
```bash
# Terminal 1:
ros2 run ros2_learning_bot hello_publisher

# Terminal 2:
ros2 run ros2_learning_bot hello_subscriber
# Should see message count incrementing
```

---

### Exercise 1.3: Echo with Transformation
**Goal**: Modify messages as they pass through.

**Tasks**:
1. Open `01_basics/talker_listener.py`
2. Modify the callback to transform messages:
   - Option A: Convert to uppercase
   - Option B: Reverse the string
   - Option C: Add timestamp

**Test Commands**:
```bash
# Run the node
ros2 run ros2_learning_bot talker_listener

# In another terminal, publish test messages:
ros2 topic pub /input std_msgs/msg/String "data: 'test message'" --once

# Listen to output:
ros2 topic echo /output
```

---

## Module 2: Robot Control

### Exercise 2.1: New Movement Pattern
**Goal**: Make the robot move in a new pattern.

**Tasks**:
1. Open `02_robot_control/simple_mover.py`
2. Create a new state for moving in a zigzag pattern
3. Alternate between:
   - Move forward-left for 2 seconds
   - Move forward-right for 2 seconds

**Starter Code**:
```python
# In the state machine, add:
STATE_ZIGZAG_LEFT = 'zigzag_left'
STATE_ZIGZAG_RIGHT = 'zigzag_right'

# In the control loop, handle these states:
# zigzag_left: linear.x = 0.15, angular.z = 0.3
# zigzag_right: linear.x = 0.15, angular.z = -0.3
```

---

### Exercise 2.2: Drive a Triangle
**Goal**: Modify square_path to drive a triangle.

**Tasks**:
1. Open `02_robot_control/square_path.py`
2. Find the `TrianglePath` class (already started!)
3. Complete it to make the robot drive in an equilateral triangle
4. Test with different side lengths

**Key Changes**:
- Triangle has 3 sides (not 4)
- Each turn is 120 degrees (not 90)
- Turn angle: `2 * math.pi / 3` radians

---

### Exercise 2.3: Speed Controls for Teleop
**Goal**: Add more controls to keyboard teleop.

**Tasks**:
1. Open `02_robot_control/keyboard_teleop.py`
2. Add these features:
   - Press 'T' for "turbo mode" (double speed)
   - Press 'H' to print current speeds
   - Diagonal movement (W+A, W+D, etc.)

**Hints**:
- For diagonal, set both linear.x AND angular.z
- Store turbo_mode as a boolean
- Toggle turbo on each 'T' press

---

## Module 3: Sensors

### Exercise 3.1: Obstacle Detection Zones
**Goal**: Detect obstacles in specific directions.

**Tasks**:
1. Open `03_sensors/laser_scan_reader.py`
2. Create a function that returns obstacle status:
   ```python
   def check_zones(self, scan):
       """
       Returns dict with True/False for each zone:
       {'front': bool, 'left': bool, 'right': bool, 'back': bool}
       """
   ```
3. An obstacle exists if distance < 0.5m

**Test**:
```bash
# Move robot near walls and verify zone detection
ros2 run ros2_learning_bot laser_scan_reader
```

---

### Exercise 3.2: Path Logger
**Goal**: Log robot position to a file.

**Tasks**:
1. Open `03_sensors/odometry_tracker.py`
2. Add file logging:
   - Create file `robot_path.csv` on startup
   - Write timestamp, x, y, heading every second
   - Close file properly on shutdown

**Starter Code**:
```python
def __init__(self):
    # ... existing code ...
    self.log_file = open('robot_path.csv', 'w')
    self.log_file.write('timestamp,x,y,heading\n')

def log_to_file(self):
    timestamp = self.get_clock().now().seconds_nanoseconds()[0]
    self.log_file.write(
        f'{timestamp},{self.robot_state_.x:.3f},'
        f'{self.robot_state_.y:.3f},{self.robot_state_.yaw:.3f}\n'
    )
```

---

### Exercise 3.3: Custom Visualization Markers
**Goal**: Add new marker types to RViz.

**Tasks**:
1. Open `03_sensors/sensor_visualizer.py`
2. Complete the `create_fov_marker()` function
3. Add a triangular field-of-view indicator showing:
   - 60-degree cone from robot front
   - 2 meter range
   - Semi-transparent green color

**Marker Tips**:
- Use `Marker.LINE_STRIP` for the outline
- Create 3 points: robot position, left edge, right edge
- Set alpha < 1.0 for transparency

---

## Module 4: Behaviors

### Exercise 4.1: Left Wall Follower
**Goal**: Modify wall_follower to follow left wall instead.

**Tasks**:
1. Open `04_behaviors/wall_follower.py`
2. Change angle references:
   - FRONT_LEFT_ANGLE instead of FRONT_RIGHT
   - LEFT_ANGLE instead of RIGHT_ANGLE
3. Reverse the angular velocity signs
4. Test in simulation

**Key Changes**:
```python
# Left side angles:
FRONT_LEFT_ANGLE = 45    # Instead of 315
LEFT_ANGLE = 90          # Instead of 270
BACK_LEFT_ANGLE = 135    # Instead of 225

# In execute_follow_wall, reverse sign:
angular_vel = -self.kp_ * error  # Note the negative!
```

---

### Exercise 4.2: Smarter Obstacle Avoidance
**Goal**: Add reverse behavior when cornered.

**Tasks**:
1. Open `04_behaviors/obstacle_avoider.py`
2. Add stuck detection:
   - If turning in place for more than 3 seconds, declare "stuck"
   - When stuck: reverse for 1 second, then turn 90 degrees
3. Test in corners of the arena

**Starter Code**:
```python
# Add to __init__:
self.stuck_start_time_ = None
self.reversing_ = False

# In decide_action, before turning:
if self.stuck_start_time_ is None:
    self.stuck_start_time_ = self.get_clock().now()

stuck_duration = (self.get_clock().now() - self.stuck_start_time_).nanoseconds / 1e9
if stuck_duration > 3.0 and not self.reversing_:
    self.reversing_ = True
    # ... reverse logic ...
```

---

### Exercise 4.3: Waypoint Following
**Goal**: Make go_to_goal visit multiple points.

**Tasks**:
1. Open `04_behaviors/go_to_goal.py`
2. Complete the `WaypointFollower` class
3. Create a patrol route visiting 4 corners
4. Make it loop forever

**Waypoints for patrol**:
```python
waypoints = [
    (3.0, 3.0),
    (3.0, -3.0),
    (-3.0, -3.0),
    (-3.0, 3.0),
]
```

---

## Challenge Projects

### Challenge 1: Maze Solver
**Difficulty**: ★★★☆☆

**Goal**: Navigate from start to end of a maze.

**Approach**:
1. Use wall_follower as the base behavior
2. Add goal checking (detect when reached end)
3. Modify to follow right-hand rule consistently

**Extensions**:
- Add dead-end detection
- Remember visited areas
- Find shortest path

---

### Challenge 2: Object Tracker
**Difficulty**: ★★★★☆

**Goal**: Follow a moving object (using laser data).

**Approach**:
1. Detect cluster of close points (the "object")
2. Calculate center of cluster
3. Turn to face object and maintain distance

**Hints**:
- Look for sudden distance changes in laser scan
- Track object across multiple scans
- Use go_to_goal logic to approach

---

### Challenge 3: Patrol Bot
**Difficulty**: ★★★☆☆

**Goal**: Visit waypoints while avoiding obstacles.

**Approach**:
1. Combine go_to_goal with obstacle_avoider
2. When path blocked, temporarily avoid
3. Resume goal-seeking when clear

**Architecture**:
```
                    ┌─────────────────┐
  /odom ──────────▶│                 │
                    │  Patrol Bot    │──────▶ /cmd_vel
  /scan ──────────▶│                 │
                    └─────────────────┘
```

---

### Challenge 4: Room Mapper
**Difficulty**: ★★★★★

**Goal**: Explore and create a simple map.

**Approach**:
1. Drive around collecting laser scans
2. Transform points to world frame using odometry
3. Create occupancy grid (obstacles vs free space)
4. Visualize in RViz

**Note**: This is advanced! Consider using the nav2 package for full SLAM.

---

## Tips for All Exercises

### Testing Approach
1. Make small changes
2. Test immediately
3. Use print statements liberally
4. Check topic echoes for debugging

### Common Debugging Commands
```bash
# See what messages look like:
ros2 topic echo /scan --once

# Check if node is running:
ros2 node list | grep my_node

# View node connections:
ros2 run rqt_graph rqt_graph
```

### When Stuck
1. Check the logs for errors
2. Verify topics exist: `ros2 topic list`
3. Test with simple values first
4. Read the code comments - they have hints!

---

## Solutions

Solutions are NOT provided! Learning comes from struggling with problems.

If truly stuck:
1. Re-read the relevant code comments
2. Check CONCEPTS.md for theory
3. Look at working examples in the same module
4. Search ROS2 documentation

Good luck, and happy learning!
