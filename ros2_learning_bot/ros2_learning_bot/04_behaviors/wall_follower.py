#!/usr/bin/env python3
"""
Wall Follower - Autonomous Wall Following Behavior
===================================================

This node makes the robot follow along a wall, maintaining a
constant distance. It's a classic robot behavior used in maze
solving and room navigation.

LEARNING OBJECTIVES:
- Implement a reactive control behavior
- Use laser scan data for navigation
- Understand proportional (P) control
- Learn state machine design for behaviors

HOW IT WORKS:
    The robot uses laser scan data to detect walls on its right side.
    A proportional controller adjusts angular velocity to maintain
    the desired wall distance:
    - Too close to wall -> turn left
    - Too far from wall -> turn right
    - At correct distance -> go straight

    States:
    1. FIND_WALL:   No wall detected, search for one
    2. ALIGN_WALL:  Wall found, turn to be parallel
    3. FOLLOW_WALL: Main behavior - follow the wall

RUN THIS NODE:
    ros2 launch ros2_learning_bot visualization.launch.py
    ros2 run ros2_learning_bot wall_follower

PARAMETERS:
    - wall_distance: Target distance from wall (default 0.3m)
    - linear_speed: Forward velocity (default 0.15 m/s)
    - kp: Proportional gain (default 1.5)

EXERCISE:
    1. Modify to follow the LEFT wall instead of right
    2. Add PID control instead of just P control
    3. Handle inside and outside corners smoothly
    4. Add wall-finding behavior when no wall is detected
"""

import math
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import Twist

from ros2_learning_bot.utils.helpers import clamp


class WallFollower(Node):
    """
    A node that follows walls using laser scan data.

    LEARNING POINT: Proportional Control
    ------------------------------------
    Proportional control is the simplest feedback control:

        output = Kp * error

    Where:
    - Kp is the "gain" (how aggressively to respond)
    - error is the difference between desired and actual value

    For wall following:
    - error = desired_distance - actual_distance
    - output = angular_velocity (turn rate)

    If Kp is too small: Slow response, may hit wall
    If Kp is too large: Oscillation, unstable behavior

    The "P" in PID stands for Proportional.
    I = Integral (accumulates error over time)
    D = Derivative (responds to rate of change)

    For beginners, P control is often sufficient!

    Attributes:
        state_: Current behavior state
        latest_scan_: Most recent laser scan data
        velocity_pub_: Publisher for velocity commands
    """

    # -------------------------------------------------------------------------
    # Configuration
    # -------------------------------------------------------------------------

    # Target distance from wall (meters)
    WALL_DISTANCE = 0.35

    # Speed settings
    LINEAR_SPEED = 0.12      # Forward speed (m/s)
    MAX_ANGULAR_SPEED = 1.0  # Maximum turn rate (rad/s)

    # Control gains
    KP = 1.5  # Proportional gain for distance error

    # Sensor angles (degrees) - for right wall following
    FRONT_ANGLE = 0
    FRONT_RIGHT_ANGLE = 315   # 45 degrees right of front
    RIGHT_ANGLE = 270         # Directly right
    BACK_RIGHT_ANGLE = 225    # 45 degrees right of back

    # Distance thresholds
    MIN_FRONT_DISTANCE = 0.4  # Stop if obstacle this close in front
    MAX_WALL_DISTANCE = 1.0   # Maximum distance to consider as "wall"
    WALL_DETECT_DISTANCE = 0.8

    # States
    STATE_FIND_WALL = 'find_wall'
    STATE_ALIGN_WALL = 'align_wall'
    STATE_FOLLOW_WALL = 'follow_wall'

    def __init__(self):
        """Initialize the wall follower node."""
        super().__init__('wall_follower')

        # Declare parameters (can be set via launch file or command line)
        self.declare_parameter('wall_distance', self.WALL_DISTANCE)
        self.declare_parameter('linear_speed', self.LINEAR_SPEED)
        self.declare_parameter('kp', self.KP)

        # Get parameter values
        self.wall_distance_ = self.get_parameter('wall_distance').value
        self.linear_speed_ = self.get_parameter('linear_speed').value
        self.kp_ = self.get_parameter('kp').value

        # Publishers and subscribers
        self.velocity_pub_ = self.create_publisher(Twist, '/cmd_vel', 10)

        self.scan_sub_ = self.create_subscription(
            LaserScan,
            '/scan',
            self.scan_callback,
            10
        )

        # State variables
        self.state_ = self.STATE_FIND_WALL
        self.latest_scan_ = None

        # Control loop (10 Hz)
        self.control_timer_ = self.create_timer(0.1, self.control_loop)

        self.get_logger().info('WallFollower started!')
        self.get_logger().info(f'Target wall distance: {self.wall_distance_:.2f}m')
        self.get_logger().info(f'Linear speed: {self.linear_speed_:.2f} m/s')
        self.get_logger().info(f'Kp gain: {self.kp_:.2f}')

    def scan_callback(self, msg):
        """Store the latest laser scan data."""
        self.latest_scan_ = msg

    def control_loop(self):
        """
        Main control loop - executes the current behavior state.

        LEARNING POINT: State Machine for Behaviors
        --------------------------------------------
        Breaking behavior into states makes it:
        - Easier to understand and debug
        - Modular (can add/remove states)
        - Robust (handle different situations)

        Each state:
        - Performs actions (publish velocities)
        - Checks transitions (should I change state?)
        """
        if self.latest_scan_ is None:
            return

        # Get distances in key directions
        distances = self.get_wall_distances()

        # Execute current state
        if self.state_ == self.STATE_FIND_WALL:
            self.execute_find_wall(distances)

        elif self.state_ == self.STATE_ALIGN_WALL:
            self.execute_align_wall(distances)

        elif self.state_ == self.STATE_FOLLOW_WALL:
            self.execute_follow_wall(distances)

    def get_wall_distances(self):
        """
        Get distances to walls/obstacles in key directions.

        Returns:
            Dictionary with distances: front, front_right, right, back_right
        """
        scan = self.latest_scan_

        return {
            'front': self.get_distance_at_angle(scan, self.FRONT_ANGLE),
            'front_right': self.get_distance_at_angle(scan, self.FRONT_RIGHT_ANGLE),
            'right': self.get_distance_at_angle(scan, self.RIGHT_ANGLE),
            'back_right': self.get_distance_at_angle(scan, self.BACK_RIGHT_ANGLE),
        }

    def get_distance_at_angle(self, scan, angle_degrees):
        """
        Get laser distance at a specific angle.

        Args:
            scan: LaserScan message
            angle_degrees: Angle in degrees (0=front, 270=right)

        Returns:
            Distance in meters (or inf if invalid)
        """
        # Convert degrees to radians
        angle_rad = math.radians(angle_degrees)

        # Calculate index in ranges array
        # Assuming angle_min=0, angle_max=2*pi for most simulators
        index = int((angle_rad - scan.angle_min) / scan.angle_increment)
        index = index % len(scan.ranges)

        distance = scan.ranges[index]

        # Validate reading
        if math.isnan(distance) or math.isinf(distance):
            return float('inf')
        if distance < scan.range_min or distance > scan.range_max:
            return float('inf')

        return distance

    # =========================================================================
    # STATE IMPLEMENTATIONS
    # =========================================================================

    def execute_find_wall(self, distances):
        """
        State: Find a wall to follow.

        Behavior: Move forward and turn right until a wall is detected
        on the right side.

        Transition: When wall detected on right -> ALIGN_WALL
        """
        right_dist = distances['right']

        self.get_logger().info(
            f'FIND_WALL: right={right_dist:.2f}m',
            throttle_duration_sec=1.0
        )

        if right_dist < self.WALL_DETECT_DISTANCE:
            # Wall found! Transition to align
            self.get_logger().info('Wall found! Aligning...')
            self.transition_to(self.STATE_ALIGN_WALL)
            return

        # No wall - move forward and turn slightly right to search
        twist = Twist()
        twist.linear.x = self.linear_speed_
        twist.angular.z = -0.3  # Turn right to find wall
        self.velocity_pub_.publish(twist)

    def execute_align_wall(self, distances):
        """
        State: Align parallel to the wall.

        Behavior: Turn until the front_right and back_right distances
        are similar (robot is parallel to wall).

        Transition: When aligned -> FOLLOW_WALL
        """
        front_right = distances['front_right']
        back_right = distances['back_right']

        # Check if parallel (distances roughly equal)
        diff = abs(front_right - back_right)

        self.get_logger().info(
            f'ALIGN: fr={front_right:.2f}m, br={back_right:.2f}m, diff={diff:.2f}m',
            throttle_duration_sec=0.5
        )

        if diff < 0.1:
            # Aligned! Start following
            self.get_logger().info('Aligned! Following wall...')
            self.transition_to(self.STATE_FOLLOW_WALL)
            return

        # Turn to align
        twist = Twist()
        if front_right < back_right:
            # Front closer - turn left
            twist.angular.z = 0.3
        else:
            # Back closer - turn right
            twist.angular.z = -0.3
        self.velocity_pub_.publish(twist)

    def execute_follow_wall(self, distances):
        """
        State: Follow the wall while maintaining target distance.

        LEARNING POINT: Proportional Control in Action
        -----------------------------------------------
        Here we implement P control:

        error = desired_distance - actual_distance

        If error > 0: We're too close, turn away (positive angular.z)
        If error < 0: We're too far, turn toward (negative angular.z)

        angular_velocity = Kp * error

        The Kp gain determines how aggressively we correct.
        """
        front_dist = distances['front']
        right_dist = distances['right']

        # Check for obstacle directly ahead
        if front_dist < self.MIN_FRONT_DISTANCE:
            self.get_logger().warn('Obstacle ahead! Turning left.')
            twist = Twist()
            twist.angular.z = 0.5
            self.velocity_pub_.publish(twist)
            return

        # Check if we lost the wall
        if right_dist > self.MAX_WALL_DISTANCE:
            self.get_logger().warn('Lost wall! Searching...')
            self.transition_to(self.STATE_FIND_WALL)
            return

        # =================================================================
        # PROPORTIONAL CONTROL
        # =================================================================
        # error = desired - actual
        # Positive error = too close to wall
        # Negative error = too far from wall

        error = self.wall_distance_ - right_dist

        # Calculate angular velocity
        # Positive angular.z = turn left (away from wall)
        # Negative angular.z = turn right (toward wall)
        angular_vel = self.kp_ * error

        # Clamp to maximum turn rate
        angular_vel = clamp(angular_vel, -self.MAX_ANGULAR_SPEED, self.MAX_ANGULAR_SPEED)

        # Reduce forward speed when turning sharply
        speed_factor = 1.0 - 0.5 * abs(angular_vel) / self.MAX_ANGULAR_SPEED
        linear_vel = self.linear_speed_ * speed_factor

        self.get_logger().info(
            f'FOLLOW: right={right_dist:.2f}m, error={error:.2f}m, '
            f'angular={angular_vel:.2f}',
            throttle_duration_sec=0.5
        )

        # Publish velocity command
        twist = Twist()
        twist.linear.x = linear_vel
        twist.angular.z = angular_vel
        self.velocity_pub_.publish(twist)

    def transition_to(self, new_state):
        """Transition to a new behavior state."""
        self.get_logger().info(f'State: {self.state_} -> {new_state}')
        self.state_ = new_state

    def stop(self):
        """Stop the robot."""
        self.velocity_pub_.publish(Twist())


def main(args=None):
    """Main entry point."""
    rclpy.init(args=args)

    node = WallFollower()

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
