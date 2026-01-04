"""
Utility Helper Functions
========================

This module contains common utility functions used throughout the
ros2_learning_bot package. These include mathematical operations,
coordinate transformations, and other helpful utilities.

LEARNING OBJECTIVES:
- Understand quaternion to Euler angle conversion
- Learn about angle normalization
- Practice with geometric calculations for robotics
"""

import math
from typing import Tuple


# =============================================================================
# LEARNING POINT: Quaternions and Euler Angles
# -----------------------------------------------------------------------------
# Quaternions are a way to represent 3D rotations using 4 numbers (x, y, z, w).
# They avoid "gimbal lock" problems that Euler angles have.
#
# ROS2 uses quaternions for all orientation data (in Odometry, Pose, etc.)
# But humans find Euler angles (roll, pitch, yaw) easier to understand.
#
# Key things to understand:
# 1. Quaternions have 4 components: x, y, z, w
# 2. For 2D robots, we mostly care about yaw (rotation around z-axis)
# 3. Roll = rotation around x-axis, Pitch = rotation around y-axis
#
# Try this: Print the quaternion values from /odom and compare to yaw angle
# =============================================================================


def quaternion_to_euler(x: float, y: float, z: float, w: float) -> Tuple[float, float, float]:
    """
    Convert a quaternion to Euler angles (roll, pitch, yaw).

    This is one of the most commonly used conversions in robotics!
    For ground robots, you'll mostly use the yaw (rotation around z-axis).

    Args:
        x: Quaternion x component
        y: Quaternion y component
        z: Quaternion z component
        w: Quaternion w component (scalar part)

    Returns:
        Tuple of (roll, pitch, yaw) in radians
        - roll:  Rotation around x-axis (left/right tilt)
        - pitch: Rotation around y-axis (forward/backward tilt)
        - yaw:   Rotation around z-axis (heading direction)

    Example:
        >>> # Get yaw from an Odometry message
        >>> roll, pitch, yaw = quaternion_to_euler(
        ...     odom.pose.pose.orientation.x,
        ...     odom.pose.pose.orientation.y,
        ...     odom.pose.pose.orientation.z,
        ...     odom.pose.pose.orientation.w
        ... )
        >>> print(f"Robot heading: {math.degrees(yaw):.1f} degrees")
    """
    # Roll (x-axis rotation)
    sinr_cosp = 2.0 * (w * x + y * z)
    cosr_cosp = 1.0 - 2.0 * (x * x + y * y)
    roll = math.atan2(sinr_cosp, cosr_cosp)

    # Pitch (y-axis rotation)
    sinp = 2.0 * (w * y - z * x)
    if abs(sinp) >= 1:
        # Use 90 degrees if out of range (gimbal lock)
        pitch = math.copysign(math.pi / 2, sinp)
    else:
        pitch = math.asin(sinp)

    # Yaw (z-axis rotation) - Most important for ground robots!
    siny_cosp = 2.0 * (w * z + x * y)
    cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
    yaw = math.atan2(siny_cosp, cosy_cosp)

    return roll, pitch, yaw


def euler_to_quaternion(roll: float, pitch: float, yaw: float) -> Tuple[float, float, float, float]:
    """
    Convert Euler angles to a quaternion.

    Useful when you need to set an orientation in a message.

    Args:
        roll:  Rotation around x-axis (radians)
        pitch: Rotation around y-axis (radians)
        yaw:   Rotation around z-axis (radians)

    Returns:
        Tuple of (x, y, z, w) quaternion components

    Example:
        >>> # Create orientation for facing 90 degrees (east)
        >>> x, y, z, w = euler_to_quaternion(0, 0, math.pi/2)
        >>> pose.orientation.x = x
        >>> pose.orientation.y = y
        >>> pose.orientation.z = z
        >>> pose.orientation.w = w
    """
    # Pre-compute half angles
    cy = math.cos(yaw * 0.5)
    sy = math.sin(yaw * 0.5)
    cp = math.cos(pitch * 0.5)
    sp = math.sin(pitch * 0.5)
    cr = math.cos(roll * 0.5)
    sr = math.sin(roll * 0.5)

    # Calculate quaternion components
    w = cr * cp * cy + sr * sp * sy
    x = sr * cp * cy - cr * sp * sy
    y = cr * sp * cy + sr * cp * sy
    z = cr * cp * sy - sr * sp * cy

    return x, y, z, w


# =============================================================================
# LEARNING POINT: Angle Normalization
# -----------------------------------------------------------------------------
# Angles can accumulate beyond -pi to pi (or -180 to 180 degrees).
# For example, turning 3 full circles would give you 6*pi radians.
#
# Normalizing keeps angles in a consistent range, making calculations easier.
#
# Key things to understand:
# 1. Most ROS2 angle calculations expect values in [-pi, pi]
# 2. Without normalization, angle differences can be wrong
# 3. Example: -179 degrees to +179 degrees should be 2 degrees, not 358!
#
# Try this: Compare angle difference with and without normalization
# =============================================================================


def normalize_angle(angle: float) -> float:
    """
    Normalize an angle to the range [-pi, pi].

    This is ESSENTIAL for calculating angle differences correctly!

    Args:
        angle: Input angle in radians

    Returns:
        Angle in the range [-pi, pi]

    Example:
        >>> # Robot turned 450 degrees (1.25 full rotations)
        >>> raw_angle = math.radians(450)
        >>> normalized = normalize_angle(raw_angle)
        >>> print(f"Normalized: {math.degrees(normalized):.1f} degrees")
        Normalized: 90.0 degrees
    """
    # Use modulo to bring into range [0, 2*pi), then shift to [-pi, pi]
    while angle > math.pi:
        angle -= 2.0 * math.pi
    while angle < -math.pi:
        angle += 2.0 * math.pi
    return angle


def clamp(value: float, min_value: float, max_value: float) -> float:
    """
    Clamp a value to a specified range.

    Useful for limiting velocities to safe ranges.

    Args:
        value:     The value to clamp
        min_value: Minimum allowed value
        max_value: Maximum allowed value

    Returns:
        Value clamped to [min_value, max_value]

    Example:
        >>> # Limit velocity to robot's maximum
        >>> MAX_VELOCITY = 0.22  # m/s
        >>> desired_vel = 0.5
        >>> safe_vel = clamp(desired_vel, -MAX_VELOCITY, MAX_VELOCITY)
        >>> print(f"Clamped velocity: {safe_vel} m/s")
        Clamped velocity: 0.22 m/s
    """
    return max(min_value, min(value, max_value))


# =============================================================================
# LEARNING POINT: Distance and Angle Calculations
# -----------------------------------------------------------------------------
# These are fundamental calculations for robot navigation:
# - distance_2d: How far away is the target?
# - angle_to_target: Which direction should the robot face?
#
# Key things to understand:
# 1. We use 2D calculations because ground robots move on a plane
# 2. atan2(dy, dx) gives us the angle from robot to target
# 3. The angle is relative to the world frame (not robot frame)
#
# Try this: Calculate distance and angle to a goal, then use them
#           to make the robot face and drive toward the goal
# =============================================================================


def distance_2d(x1: float, y1: float, x2: float, y2: float) -> float:
    """
    Calculate the 2D Euclidean distance between two points.

    This is the straight-line distance, ignoring any obstacles.

    Args:
        x1, y1: First point coordinates (meters)
        x2, y2: Second point coordinates (meters)

    Returns:
        Distance in meters

    Example:
        >>> # How far is the robot from the goal?
        >>> robot_x, robot_y = 1.0, 2.0
        >>> goal_x, goal_y = 4.0, 6.0
        >>> dist = distance_2d(robot_x, robot_y, goal_x, goal_y)
        >>> print(f"Distance to goal: {dist:.2f} meters")
        Distance to goal: 5.00 meters
    """
    dx = x2 - x1
    dy = y2 - y1
    return math.sqrt(dx * dx + dy * dy)


def angle_to_target(robot_x: float, robot_y: float,
                    target_x: float, target_y: float) -> float:
    """
    Calculate the angle from the robot's position to a target point.

    This gives you the direction the robot should face to head toward
    the target. The angle is in the world frame (0 = positive x-axis).

    Args:
        robot_x, robot_y:   Robot's current position
        target_x, target_y: Target position

    Returns:
        Angle in radians (range: -pi to pi)

    Example:
        >>> # Which direction should robot face to reach goal?
        >>> robot_x, robot_y = 0.0, 0.0
        >>> goal_x, goal_y = 1.0, 1.0
        >>> angle = angle_to_target(robot_x, robot_y, goal_x, goal_y)
        >>> print(f"Angle to goal: {math.degrees(angle):.1f} degrees")
        Angle to goal: 45.0 degrees
    """
    dx = target_x - robot_x
    dy = target_y - robot_y
    return math.atan2(dy, dx)


def get_sector_from_angle(angle_rad: float, num_sectors: int = 8) -> int:
    """
    Determine which sector an angle falls into.

    Useful for dividing laser scan data into directional sectors
    (front, front-left, left, etc.)

    Args:
        angle_rad:   Angle in radians
        num_sectors: Number of sectors to divide circle into

    Returns:
        Sector index (0 to num_sectors-1)
        Sector 0 is centered at angle 0 (front of robot)

    Example:
        >>> # Which sector is angle 45 degrees in? (8 sectors)
        >>> sector = get_sector_from_angle(math.radians(45), 8)
        >>> print(f"Sector: {sector}")  # Front-right
        Sector: 1
    """
    # Normalize angle to [0, 2*pi)
    angle = normalize_angle(angle_rad)
    if angle < 0:
        angle += 2 * math.pi

    # Calculate sector width and offset so sector 0 is centered at angle 0
    sector_width = 2 * math.pi / num_sectors
    offset_angle = angle + sector_width / 2

    # Handle wraparound
    if offset_angle >= 2 * math.pi:
        offset_angle -= 2 * math.pi

    return int(offset_angle / sector_width)


def linear_interpolate(start: float, end: float, t: float) -> float:
    """
    Linear interpolation between two values.

    Useful for smooth transitions in velocity or position.

    Args:
        start: Starting value
        end:   Ending value
        t:     Interpolation factor (0.0 to 1.0)

    Returns:
        Interpolated value

    Example:
        >>> # Gradually increase speed from 0 to 0.2 m/s
        >>> for t in [0.0, 0.25, 0.5, 0.75, 1.0]:
        ...     vel = linear_interpolate(0.0, 0.2, t)
        ...     print(f"t={t:.2f}: vel={vel:.3f}")
    """
    return start + (end - start) * clamp(t, 0.0, 1.0)
