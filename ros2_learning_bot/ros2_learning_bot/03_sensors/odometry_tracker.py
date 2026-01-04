#!/usr/bin/env python3
"""
Odometry Tracker - Monitoring Robot Position
=============================================

This node subscribes to odometry data and tracks the robot's
position, orientation, and movement history.

LEARNING OBJECTIVES:
- Understand the Odometry message format
- Convert quaternions to Euler angles
- Track robot position over time
- Calculate distance traveled

WHAT IS ODOMETRY?
    Odometry is the robot's estimate of its position and velocity
    based on wheel encoder data. It tells you:
    - Where the robot thinks it is (x, y, z position)
    - Which way it's facing (orientation quaternion)
    - How fast it's moving (linear and angular velocity)

    NOTE: Odometry drifts over time! It's an estimate, not truth.
    For accurate localization, use SLAM or external positioning.

RUN THIS NODE:
    ros2 launch ros2_learning_bot visualization.launch.py
    ros2 run ros2_learning_bot odometry_tracker

SEE RAW ODOMETRY:
    ros2 topic echo /odom

EXERCISE:
    1. Track the path and detect when robot returns to start
    2. Calculate total distance traveled
    3. Log when robot changes direction
    4. Create a position logger that saves to a file
"""

import math
import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry

# Import our utility classes
from ros2_learning_bot.utils.robot_state import RobotState
from ros2_learning_bot.utils.helpers import normalize_angle


class OdometryTracker(Node):
    """
    A node that tracks robot position from odometry data.

    LEARNING POINT: The Odometry Message
    -------------------------------------
    The Odometry message (nav_msgs/Odometry) contains:

    - header: Timestamp and coordinate frame
    - child_frame_id: Frame of the robot body
    - pose: Position and orientation (with covariance)
      - pose.pose.position: x, y, z coordinates
      - pose.pose.orientation: Quaternion (x, y, z, w)
    - twist: Velocity (with covariance)
      - twist.twist.linear: x, y, z velocities
      - twist.twist.angular: roll, pitch, yaw rates

    Coordinate Frame:
    - x: forward
    - y: left
    - z: up
    - Orientation is measured from x-axis, counter-clockwise

    Attributes:
        odom_subscription_: Subscription to /odom topic
        robot_state_: RobotState object for tracking
        path_history_: List of (x, y) positions for path tracking
    """

    # Configuration
    PATH_HISTORY_MAX_LENGTH = 1000  # Maximum path points to store
    LOG_INTERVAL = 1.0              # Seconds between log messages

    def __init__(self):
        """Initialize the odometry tracker node."""
        super().__init__('odometry_tracker')

        # Create subscription to odometry
        self.odom_subscription_ = self.create_subscription(
            Odometry,
            '/odom',
            self.odom_callback,
            10
        )

        # Initialize robot state tracker
        self.robot_state_ = RobotState()

        # Path history for tracking movement
        self.path_history_ = []

        # Remember starting position (for "return to start" detection)
        self.start_position_ = None

        # Timer for periodic logging
        self.log_timer_ = self.create_timer(self.LOG_INTERVAL, self.log_state)

        # Statistics
        self.message_count_ = 0

        self.get_logger().info('OdometryTracker started!')
        self.get_logger().info('Waiting for odometry data on /odom...')

    def odom_callback(self, msg):
        """
        Called when new odometry data arrives.

        LEARNING POINT: Processing Odometry
        ------------------------------------
        Odometry arrives at high frequency (20-100 Hz typically).
        Here we:
        1. Update our robot state tracker
        2. Store position in path history
        3. Do quick checks (don't do heavy processing here!)

        Args:
            msg: The Odometry message
        """
        self.message_count_ += 1

        # Update our robot state from the odometry message
        # The RobotState class handles quaternion conversion, etc.
        self.robot_state_.update_from_odometry(msg)

        # Store starting position on first message
        if self.start_position_ is None:
            self.start_position_ = (self.robot_state_.x, self.robot_state_.y)
            self.get_logger().info(
                f'Start position: ({self.start_position_[0]:.2f}, '
                f'{self.start_position_[1]:.2f})'
            )

        # Add to path history (limit size)
        self.path_history_.append((self.robot_state_.x, self.robot_state_.y))
        if len(self.path_history_) > self.PATH_HISTORY_MAX_LENGTH:
            self.path_history_.pop(0)

    def log_state(self):
        """
        Periodically log the robot state.

        Called by a timer, not for every odometry message.
        """
        if self.message_count_ == 0:
            return  # No data yet

        state = self.robot_state_

        # Position and heading
        self.get_logger().info(
            f'Position: ({state.x:.3f}, {state.y:.3f}) m, '
            f'Heading: {state.get_yaw_degrees():.1f} deg'
        )

        # Velocity
        self.get_logger().info(
            f'Velocity: {state.linear_velocity:.3f} m/s, '
            f'{math.degrees(state.angular_velocity):.1f} deg/s'
        )

        # Distance traveled
        self.get_logger().info(
            f'Total distance: {state.total_distance:.3f} m'
        )

        # Check if back at start
        if self.start_position_ is not None:
            dist_to_start = state.distance_to(*self.start_position_)
            if dist_to_start < 0.15 and state.total_distance > 0.5:
                self.get_logger().info(
                    f'Near start position! Distance: {dist_to_start:.2f} m'
                )

    # =========================================================================
    # UTILITY METHODS
    # =========================================================================

    def get_current_pose(self):
        """
        Get the current robot pose.

        Returns:
            Tuple of (x, y, yaw) where x,y are in meters and yaw in radians
        """
        return self.robot_state_.get_pose()

    def get_distance_from_start(self):
        """
        Get the straight-line distance from the starting position.

        Returns:
            Distance in meters, or 0 if no start position set
        """
        if self.start_position_ is None:
            return 0.0
        return self.robot_state_.distance_to(*self.start_position_)

    def get_total_distance_traveled(self):
        """
        Get the total distance the robot has traveled.

        This is the cumulative path length, not straight-line distance.

        Returns:
            Total distance in meters
        """
        return self.robot_state_.total_distance

    def get_path_history(self):
        """
        Get the recorded path history.

        Returns:
            List of (x, y) tuples representing the robot's path
        """
        return self.path_history_.copy()

    def is_moving(self):
        """
        Check if the robot is currently moving.

        Returns:
            True if robot is moving, False if stationary
        """
        return self.robot_state_.is_moving

    def is_at_position(self, x, y, tolerance=0.1):
        """
        Check if robot is at a specific position.

        Args:
            x: Target x coordinate
            y: Target y coordinate
            tolerance: Distance tolerance in meters

        Returns:
            True if robot is within tolerance of target
        """
        return self.robot_state_.is_at_position(x, y, tolerance)

    # =========================================================================
    # EXERCISE METHODS
    # =========================================================================

    def detect_direction_change(self, threshold_degrees=45):
        """
        EXERCISE: Detect when robot changes direction significantly.

        This is useful for logging turns or detecting path changes.

        Args:
            threshold_degrees: Minimum angle change to detect

        Returns:
            True if direction changed significantly

        Hints:
        - Store previous heading in instance variable
        - Compare current heading to previous
        - Use normalize_angle() to handle wraparound
        """
        # Initialize previous heading on first call
        if not hasattr(self, '_prev_heading'):
            self._prev_heading = self.robot_state_.yaw
            return False

        # Calculate heading change
        heading_change = normalize_angle(
            self.robot_state_.yaw - self._prev_heading
        )

        # Update previous heading
        self._prev_heading = self.robot_state_.yaw

        # Check if change exceeds threshold
        return abs(math.degrees(heading_change)) > threshold_degrees

    def check_return_to_start(self, position_tolerance=0.2, heading_tolerance=0.3):
        """
        EXERCISE: Check if robot has returned to starting pose.

        More sophisticated than just checking position - also
        checks if robot is facing the same direction.

        Args:
            position_tolerance: Distance tolerance (meters)
            heading_tolerance: Heading tolerance (radians)

        Returns:
            True if robot is back at start position and heading

        Hints:
        - Use robot_state_.is_at_position()
        - Compare current yaw to initial yaw
        - Don't trigger on first few seconds!
        """
        if self.start_position_ is None:
            return False

        # Don't trigger too early
        if self.robot_state_.total_distance < 0.5:
            return False

        # Check position
        at_start = self.robot_state_.is_at_position(
            *self.start_position_,
            tolerance=position_tolerance
        )

        return at_start


def main(args=None):
    """Main entry point."""
    rclpy.init(args=args)

    node = OdometryTracker()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        # Print final statistics
        node.get_logger().info('--- Final Statistics ---')
        node.get_logger().info(
            f'Total messages received: {node.message_count_}'
        )
        node.get_logger().info(
            f'Total distance traveled: {node.get_total_distance_traveled():.3f} m'
        )
        node.get_logger().info(
            f'Distance from start: {node.get_distance_from_start():.3f} m'
        )
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
