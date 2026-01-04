"""
Robot State Tracking
====================

This module provides a class for tracking and managing robot state
information from odometry and other sensor data.

LEARNING OBJECTIVES:
- Understand how to maintain robot state in ROS2 nodes
- Learn to process Odometry messages
- Practice calculating derived values (distance traveled, heading, etc.)
"""

import math
from dataclasses import dataclass, field
from typing import Optional, Tuple
from .helpers import quaternion_to_euler, normalize_angle, distance_2d


# =============================================================================
# LEARNING POINT: Dataclasses
# -----------------------------------------------------------------------------
# Python dataclasses automatically generate __init__, __repr__, etc.
# They're perfect for storing structured data like robot state.
#
# Key things to understand:
# 1. @dataclass decorator generates boilerplate code
# 2. Type hints (float, bool) document expected types
# 3. field(default=...) sets default values
#
# Try this: Add new fields to track additional state information
# =============================================================================


@dataclass
class RobotState:
    """
    Tracks the current state of the robot.

    This class aggregates data from various sources (odometry, sensors)
    into a single, convenient state object.

    Attributes:
        x:        X position in meters (from odometry)
        y:        Y position in meters (from odometry)
        yaw:      Heading angle in radians (from odometry quaternion)
        linear_velocity:  Current forward velocity (m/s)
        angular_velocity: Current rotational velocity (rad/s)
        total_distance:   Total distance traveled since start (m)
        is_moving:        True if robot is currently moving

    Example:
        >>> state = RobotState()
        >>> state.update_from_odometry(odom_msg)
        >>> print(f"Robot at ({state.x:.2f}, {state.y:.2f})")
        >>> print(f"Heading: {math.degrees(state.yaw):.1f} degrees")
    """

    # Position (meters)
    x: float = 0.0
    y: float = 0.0

    # Orientation (radians, from quaternion)
    yaw: float = 0.0
    pitch: float = 0.0
    roll: float = 0.0

    # Velocities
    linear_velocity: float = 0.0
    angular_velocity: float = 0.0

    # Tracking
    total_distance: float = 0.0
    is_moving: bool = False

    # Internal state for distance calculation
    _prev_x: float = field(default=0.0, repr=False)
    _prev_y: float = field(default=0.0, repr=False)
    _initialized: bool = field(default=False, repr=False)

    # Movement threshold (m/s) - below this is considered stopped
    MOVEMENT_THRESHOLD: float = field(default=0.01, repr=False)

    def update_from_odometry(self, odom_msg) -> None:
        """
        Update robot state from an Odometry message.

        This is typically called in the odometry subscriber callback.

        Args:
            odom_msg: nav_msgs/Odometry message

        Example:
            >>> def odom_callback(self, msg):
            ...     self.state.update_from_odometry(msg)
            ...     self.get_logger().info(
            ...         f"Position: ({self.state.x:.2f}, {self.state.y:.2f})"
            ...     )
        """
        # =================================================================
        # LEARNING POINT: Accessing Odometry Message Fields
        # -----------------------------------------------------------------
        # Odometry messages have a nested structure:
        # - odom.pose.pose.position     (x, y, z coordinates)
        # - odom.pose.pose.orientation  (quaternion: x, y, z, w)
        # - odom.twist.twist.linear     (linear velocity: x, y, z)
        # - odom.twist.twist.angular    (angular velocity: x, y, z)
        #
        # Try this: Print the raw message to see all available fields
        #           ros2 topic echo /odom
        # =================================================================

        # Extract position
        self.x = odom_msg.pose.pose.position.x
        self.y = odom_msg.pose.pose.position.y

        # Convert quaternion to Euler angles
        self.roll, self.pitch, self.yaw = quaternion_to_euler(
            odom_msg.pose.pose.orientation.x,
            odom_msg.pose.pose.orientation.y,
            odom_msg.pose.pose.orientation.z,
            odom_msg.pose.pose.orientation.w
        )

        # Extract velocities (in robot frame)
        self.linear_velocity = odom_msg.twist.twist.linear.x
        self.angular_velocity = odom_msg.twist.twist.angular.z

        # Determine if robot is moving
        self.is_moving = abs(self.linear_velocity) > self.MOVEMENT_THRESHOLD or \
                         abs(self.angular_velocity) > self.MOVEMENT_THRESHOLD

        # Update total distance traveled
        if self._initialized:
            delta_dist = distance_2d(self._prev_x, self._prev_y, self.x, self.y)
            self.total_distance += delta_dist
        else:
            self._initialized = True

        # Store current position for next update
        self._prev_x = self.x
        self._prev_y = self.y

    def get_position(self) -> Tuple[float, float]:
        """
        Get current position as a tuple.

        Returns:
            Tuple of (x, y) in meters
        """
        return (self.x, self.y)

    def get_pose(self) -> Tuple[float, float, float]:
        """
        Get current pose (position + heading) as a tuple.

        Returns:
            Tuple of (x, y, yaw) where x,y are in meters and yaw in radians
        """
        return (self.x, self.y, self.yaw)

    def distance_to(self, target_x: float, target_y: float) -> float:
        """
        Calculate distance from robot to a target point.

        Args:
            target_x: Target x coordinate (meters)
            target_y: Target y coordinate (meters)

        Returns:
            Distance in meters

        Example:
            >>> # Check if robot has reached the goal
            >>> goal = (5.0, 3.0)
            >>> if state.distance_to(*goal) < 0.1:
            ...     print("Goal reached!")
        """
        return distance_2d(self.x, self.y, target_x, target_y)

    def angle_to(self, target_x: float, target_y: float) -> float:
        """
        Calculate angle from robot to a target point (world frame).

        Args:
            target_x: Target x coordinate (meters)
            target_y: Target y coordinate (meters)

        Returns:
            Angle in radians (range: -pi to pi)

        Example:
            >>> # Get angle to face toward goal
            >>> goal = (5.0, 3.0)
            >>> angle_to_goal = state.angle_to(*goal)
            >>> print(f"Need to face: {math.degrees(angle_to_goal):.1f} deg")
        """
        dx = target_x - self.x
        dy = target_y - self.y
        return math.atan2(dy, dx)

    def heading_error_to(self, target_x: float, target_y: float) -> float:
        """
        Calculate heading error to face a target point.

        This is the angle the robot needs to turn to face the target.
        Positive = turn left, Negative = turn right.

        Args:
            target_x: Target x coordinate (meters)
            target_y: Target y coordinate (meters)

        Returns:
            Heading error in radians (range: -pi to pi)

        Example:
            >>> # Proportional control to face goal
            >>> goal = (5.0, 3.0)
            >>> error = state.heading_error_to(*goal)
            >>> angular_vel = 0.5 * error  # Simple P controller
        """
        target_angle = self.angle_to(target_x, target_y)
        error = target_angle - self.yaw
        return normalize_angle(error)

    def get_yaw_degrees(self) -> float:
        """
        Get current heading in degrees (easier to read for humans).

        Returns:
            Heading in degrees (range: -180 to 180)
        """
        return math.degrees(self.yaw)

    def reset_distance(self) -> None:
        """
        Reset the total distance counter to zero.

        Useful for starting a new distance measurement.
        """
        self.total_distance = 0.0

    def is_at_position(self, target_x: float, target_y: float,
                       tolerance: float = 0.1) -> bool:
        """
        Check if robot is at a target position within tolerance.

        Args:
            target_x:  Target x coordinate (meters)
            target_y:  Target y coordinate (meters)
            tolerance: Distance tolerance (meters)

        Returns:
            True if robot is within tolerance of target

        Example:
            >>> # Check if robot reached waypoint
            >>> waypoint = (2.0, 3.0)
            >>> if state.is_at_position(*waypoint, tolerance=0.15):
            ...     print("Waypoint reached!")
        """
        return self.distance_to(target_x, target_y) < tolerance

    def is_facing(self, target_yaw: float, tolerance: float = 0.1) -> bool:
        """
        Check if robot is facing a target direction within tolerance.

        Args:
            target_yaw: Target heading in radians
            tolerance:  Angular tolerance in radians

        Returns:
            True if robot heading is within tolerance of target

        Example:
            >>> # Check if robot is facing north (90 degrees)
            >>> if state.is_facing(math.pi/2, tolerance=0.05):
            ...     print("Facing north!")
        """
        error = abs(normalize_angle(self.yaw - target_yaw))
        return error < tolerance

    def __str__(self) -> str:
        """Human-readable state representation."""
        return (
            f"RobotState(\n"
            f"  position: ({self.x:.3f}, {self.y:.3f}) m\n"
            f"  heading:  {self.get_yaw_degrees():.1f} deg\n"
            f"  velocity: {self.linear_velocity:.3f} m/s, "
            f"{math.degrees(self.angular_velocity):.1f} deg/s\n"
            f"  distance: {self.total_distance:.3f} m traveled\n"
            f"  moving:   {self.is_moving}\n"
            f")"
        )
