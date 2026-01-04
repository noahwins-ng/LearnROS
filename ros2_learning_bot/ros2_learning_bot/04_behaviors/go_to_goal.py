#!/usr/bin/env python3
"""
Go To Goal - Navigate to a Target Position
============================================

This node makes the robot navigate to a specified (x, y) coordinate
using odometry feedback and proportional control.

LEARNING OBJECTIVES:
- Implement goal-based navigation
- Use odometry for feedback control
- Understand heading error calculation
- Learn two-stage control (rotate then drive)

HOW IT WORKS:
    The robot navigates to a goal in two phases:
    1. ROTATE: Turn to face the goal
    2. DRIVE: Move toward the goal while correcting heading

    Uses proportional control for both:
    - Angular velocity proportional to heading error
    - Linear velocity based on distance (slow down near goal)

RUN THIS NODE:
    ros2 launch ros2_learning_bot visualization.launch.py
    ros2 run ros2_learning_bot go_to_goal --ros-args -p goal_x:=2.0 -p goal_y:=1.0

PARAMETERS:
    - goal_x: Target x coordinate (default 1.0)
    - goal_y: Target y coordinate (default 0.0)
    - goal_tolerance: How close to get (default 0.1m)

EXERCISE:
    1. Add waypoint following (multiple goals)
    2. Combine with obstacle avoidance
    3. Add a timeout if goal is unreachable
    4. Implement pure pursuit controller
"""

import math
import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from geometry_msgs.msg import Twist

from ros2_learning_bot.utils.robot_state import RobotState
from ros2_learning_bot.utils.helpers import normalize_angle, clamp


class GoToGoal(Node):
    """
    A node that navigates the robot to a goal position.

    LEARNING POINT: Two-Phase Navigation
    -------------------------------------
    A simple navigation strategy:

    Phase 1 - ROTATE:
        Turn in place until facing the goal.
        This is easier than turning while moving.

    Phase 2 - DRIVE:
        Move toward the goal while making small
        heading corrections.

    When to use each phase:
    - If heading error > threshold: ROTATE
    - If heading error < threshold: DRIVE

    More advanced approaches:
    - Pure pursuit: Follow curved path
    - MPC: Model predictive control
    - DWA: Dynamic window approach

    Attributes:
        goal_x_: Target x coordinate
        goal_y_: Target y coordinate
        robot_state_: Tracks robot position
        current_state_: ROTATE, DRIVE, or REACHED
    """

    # -------------------------------------------------------------------------
    # Configuration
    # -------------------------------------------------------------------------

    # Control gains
    KP_ANGULAR = 1.5    # Proportional gain for heading control
    KP_LINEAR = 0.5     # Proportional gain for distance control

    # Speed limits
    MAX_LINEAR_SPEED = 0.2      # m/s
    MIN_LINEAR_SPEED = 0.05     # m/s (avoid creeping)
    MAX_ANGULAR_SPEED = 1.0     # rad/s

    # Thresholds
    HEADING_TOLERANCE = 0.1     # rad (~6 degrees) - switch to DRIVE
    HEADING_DEADBAND = 0.05     # rad - stop correcting
    GOAL_TOLERANCE = 0.1        # meters - declare goal reached

    # States
    STATE_ROTATE = 'rotate'
    STATE_DRIVE = 'drive'
    STATE_REACHED = 'reached'

    def __init__(self):
        """Initialize the go-to-goal node."""
        super().__init__('go_to_goal')

        # Declare parameters
        self.declare_parameter('goal_x', 1.0)
        self.declare_parameter('goal_y', 0.0)
        self.declare_parameter('goal_tolerance', self.GOAL_TOLERANCE)

        # Get parameters
        self.goal_x_ = self.get_parameter('goal_x').value
        self.goal_y_ = self.get_parameter('goal_y').value
        self.goal_tolerance_ = self.get_parameter('goal_tolerance').value

        # Publishers and subscribers
        self.velocity_pub_ = self.create_publisher(Twist, '/cmd_vel', 10)

        self.odom_sub_ = self.create_subscription(
            Odometry,
            '/odom',
            self.odom_callback,
            10
        )

        # Robot state tracking
        self.robot_state_ = RobotState()

        # Navigation state
        self.state_ = self.STATE_ROTATE
        self.goal_reached_ = False

        # Control loop at 10 Hz
        self.control_timer_ = self.create_timer(0.1, self.control_loop)

        self.get_logger().info('GoToGoal started!')
        self.get_logger().info(f'Goal: ({self.goal_x_:.2f}, {self.goal_y_:.2f})')
        self.get_logger().info(f'Tolerance: {self.goal_tolerance_:.2f}m')

    def odom_callback(self, msg):
        """Update robot state from odometry."""
        self.robot_state_.update_from_odometry(msg)

    def control_loop(self):
        """
        Main control loop - navigate toward goal.

        LEARNING POINT: Feedback Control
        ---------------------------------
        Each iteration:
        1. Measure current state (position, heading)
        2. Calculate error (difference from goal)
        3. Compute control output (velocities)
        4. Apply control (publish twist)

        This is a "closed loop" - the output affects the input
        through the robot's movement.

        Open loop would be: "drive 1 meter forward"
        Closed loop is: "drive until 1 meter from goal"
        """
        # Check if we've reached the goal
        distance = self.robot_state_.distance_to(self.goal_x_, self.goal_y_)
        heading_error = self.robot_state_.heading_error_to(self.goal_x_, self.goal_y_)

        # Log current state
        self.get_logger().info(
            f'State: {self.state_}, Distance: {distance:.2f}m, '
            f'Heading error: {math.degrees(heading_error):.1f}deg',
            throttle_duration_sec=0.5
        )

        # Check if goal reached
        if distance < self.goal_tolerance_:
            if not self.goal_reached_:
                self.goal_reached_ = True
                self.state_ = self.STATE_REACHED
                self.get_logger().info('GOAL REACHED!')
            self.stop()
            return

        # Execute current state
        if self.state_ == self.STATE_ROTATE:
            self.execute_rotate(heading_error, distance)

        elif self.state_ == self.STATE_DRIVE:
            self.execute_drive(heading_error, distance)

    def execute_rotate(self, heading_error, distance):
        """
        State: Rotate to face the goal.

        LEARNING POINT: Proportional Angular Control
        ---------------------------------------------
        angular_velocity = Kp * heading_error

        - Large error = fast turn
        - Small error = slow turn
        - Zero error = stop turning

        We stay in this state until heading error is small enough
        to start driving.

        Args:
            heading_error: Angle to goal in radians
            distance: Distance to goal in meters
        """
        # Check if aligned enough to start driving
        if abs(heading_error) < self.HEADING_TOLERANCE:
            self.get_logger().info('Aligned! Starting to drive.')
            self.state_ = self.STATE_DRIVE
            return

        # Proportional control for rotation
        angular_vel = self.KP_ANGULAR * heading_error
        angular_vel = clamp(angular_vel, -self.MAX_ANGULAR_SPEED, self.MAX_ANGULAR_SPEED)

        # Don't move forward while rotating significantly
        twist = Twist()
        twist.angular.z = angular_vel
        self.velocity_pub_.publish(twist)

    def execute_drive(self, heading_error, distance):
        """
        State: Drive toward the goal while correcting heading.

        LEARNING POINT: Combined Linear + Angular Control
        --------------------------------------------------
        While driving, we do two things:
        1. Move forward (linear.x) based on distance
        2. Correct heading (angular.z) based on heading error

        For linear velocity, we slow down as we approach the goal.
        This prevents overshooting.

        If heading error gets too large (we're veering off),
        we switch back to ROTATE state.

        Args:
            heading_error: Angle to goal in radians
            distance: Distance to goal in meters
        """
        # If heading error too large, switch back to rotate
        if abs(heading_error) > self.HEADING_TOLERANCE * 2:
            self.get_logger().info('Heading error too large, re-aligning...')
            self.state_ = self.STATE_ROTATE
            return

        # =================================================================
        # LINEAR VELOCITY CONTROL
        # =================================================================
        # Proportional to distance, but clamped to limits
        # Slow down as we approach the goal

        linear_vel = self.KP_LINEAR * distance
        linear_vel = clamp(linear_vel, self.MIN_LINEAR_SPEED, self.MAX_LINEAR_SPEED)

        # Extra slowdown very close to goal
        if distance < 0.3:
            linear_vel *= 0.7

        # =================================================================
        # ANGULAR VELOCITY CONTROL
        # =================================================================
        # Small corrections while driving
        # Don't correct if error is very small (deadband)

        if abs(heading_error) < self.HEADING_DEADBAND:
            angular_vel = 0.0
        else:
            angular_vel = self.KP_ANGULAR * heading_error
            angular_vel = clamp(
                angular_vel,
                -self.MAX_ANGULAR_SPEED * 0.5,  # Less aggressive while driving
                self.MAX_ANGULAR_SPEED * 0.5
            )

        # Publish command
        twist = Twist()
        twist.linear.x = linear_vel
        twist.angular.z = angular_vel
        self.velocity_pub_.publish(twist)

    def stop(self):
        """Stop the robot."""
        self.velocity_pub_.publish(Twist())

    def set_goal(self, x, y):
        """
        Set a new goal position.

        Args:
            x: Goal x coordinate
            y: Goal y coordinate
        """
        self.goal_x_ = x
        self.goal_y_ = y
        self.goal_reached_ = False
        self.state_ = self.STATE_ROTATE
        self.get_logger().info(f'New goal set: ({x:.2f}, {y:.2f})')


# =============================================================================
# EXERCISE: Waypoint Follower
# =============================================================================

class WaypointFollower(GoToGoal):
    """
    EXERCISE: Follow a sequence of waypoints.

    Hints:
    - Store list of waypoints
    - When goal reached, move to next waypoint
    - Handle end of waypoint list

    Example usage:
        waypoints = [(1.0, 0.0), (1.0, 1.0), (0.0, 1.0), (0.0, 0.0)]
        follower = WaypointFollower(waypoints)
    """

    def __init__(self, waypoints=None):
        super().__init__()

        # Override node name
        # Note: In practice, you'd create a new node, not inherit

        # Default waypoints (square pattern)
        self.waypoints_ = waypoints or [
            (1.0, 0.0),
            (1.0, 1.0),
            (0.0, 1.0),
            (0.0, 0.0),
        ]
        self.current_waypoint_index_ = 0

        # Set first waypoint as goal
        if self.waypoints_:
            self.goal_x_ = self.waypoints_[0][0]
            self.goal_y_ = self.waypoints_[0][1]

        self.get_logger().info(f'WaypointFollower: {len(self.waypoints_)} waypoints')

    def control_loop(self):
        """Override control loop to handle multiple waypoints."""
        # Call parent control loop
        super().control_loop()

        # Check if current goal reached
        if self.goal_reached_:
            self.current_waypoint_index_ += 1

            if self.current_waypoint_index_ < len(self.waypoints_):
                # Move to next waypoint
                next_wp = self.waypoints_[self.current_waypoint_index_]
                self.set_goal(next_wp[0], next_wp[1])
                self.get_logger().info(
                    f'Waypoint {self.current_waypoint_index_}/{len(self.waypoints_)}'
                )
            else:
                # All waypoints complete
                self.get_logger().info('All waypoints reached!')


def main(args=None):
    """Main entry point."""
    rclpy.init(args=args)

    node = GoToGoal()
    # node = WaypointFollower()  # Uncomment to try waypoints

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().info('Stopping...')
        node.stop()
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
