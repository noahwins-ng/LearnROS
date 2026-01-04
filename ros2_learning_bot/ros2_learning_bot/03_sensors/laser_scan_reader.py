#!/usr/bin/env python3
"""
Laser Scan Reader - Understanding LIDAR Data
=============================================

This node subscribes to laser scan data and shows you how to
interpret the readings. LIDAR is one of the most important
sensors for mobile robot navigation!

LEARNING OBJECTIVES:
- Understand the LaserScan message format
- Process range data from a LIDAR sensor
- Calculate distances in different directions
- Handle invalid readings (inf, nan)

HOW LIDAR WORKS:
    The laser spins 360 degrees, measuring distance at each angle.
    This creates an array of distance values, one for each ray.

    For a 360-degree scan with 1-degree resolution:
    - ranges[0]   = distance at angle_min (usually behind robot)
    - ranges[90]  = distance at 90 degrees
    - ranges[180] = distance directly in front
    - ranges[270] = distance at 270 degrees

RUN THIS NODE:
    ros2 launch ros2_learning_bot visualization.launch.py
    ros2 run ros2_learning_bot laser_scan_reader

SEE THE RAW DATA:
    ros2 topic echo /scan

EXERCISE:
    1. Detect obstacles in specific angular sectors
    2. Find the closest obstacle in any direction
    3. Create obstacle warnings at different distances
    4. Implement simple collision detection
"""

import math
import rclpy
from rclpy.node import Node

# LaserScan is the standard message type for LIDAR data
from sensor_msgs.msg import LaserScan


class LaserScanReader(Node):
    """
    A node that reads and interprets laser scan data.

    LEARNING POINT: The LaserScan Message
    --------------------------------------
    The LaserScan message contains:

    - header: Timestamp and frame_id
    - angle_min: Starting angle (radians)
    - angle_max: Ending angle (radians)
    - angle_increment: Angle between each reading (radians)
    - time_increment: Time between each reading
    - scan_time: Time for one complete scan
    - range_min: Minimum valid range value (meters)
    - range_max: Maximum valid range value (meters)
    - ranges[]: Array of distance measurements (meters)
    - intensities[]: Optional array of intensity values

    Common values for TurtleBot3:
    - angle_min: 0.0 (or -3.14)
    - angle_max: 6.28 (or 3.14)
    - range_min: 0.12 m
    - range_max: 3.5 m
    - 360 samples (1 degree resolution)

    Attributes:
        laser_subscription_: Subscription to /scan topic
        latest_scan_: Most recent scan data
    """

    # Sector definitions (in degrees)
    # Front is 0, increasing counter-clockwise
    FRONT_ANGLE = 0
    LEFT_ANGLE = 90
    BACK_ANGLE = 180
    RIGHT_ANGLE = 270

    # Sector width (degrees on each side of center)
    SECTOR_HALF_WIDTH = 15

    # Obstacle warning thresholds (meters)
    DANGER_DISTANCE = 0.3
    WARNING_DISTANCE = 0.5
    CLEAR_DISTANCE = 1.0

    def __init__(self):
        """Initialize the laser scan reader node."""
        super().__init__('laser_scan_reader')

        # Subscribe to laser scan data
        self.laser_subscription_ = self.create_subscription(
            LaserScan,
            '/scan',
            self.scan_callback,
            10
        )

        # Store latest scan for analysis
        self.latest_scan_ = None

        # Create timer to print analysis (not every scan - too fast!)
        self.analysis_timer_ = self.create_timer(1.0, self.analyze_scan)

        self.get_logger().info('LaserScanReader started!')
        self.get_logger().info('Waiting for laser scan data on /scan...')

    def scan_callback(self, msg):
        """
        Called when new laser scan data arrives.

        LEARNING POINT: High-Frequency Callbacks
        -----------------------------------------
        LIDAR data arrives very fast (10-30 Hz typically).
        Don't do heavy processing in the callback!

        Instead:
        - Store the data
        - Process it in a separate timer or when needed
        - Or process only key values (min distance, etc.)

        Args:
            msg: The LaserScan message
        """
        self.latest_scan_ = msg

        # Quick logging (only first time)
        if not hasattr(self, '_logged_scan_info'):
            self._logged_scan_info = True
            self.log_scan_info(msg)

    def log_scan_info(self, msg):
        """Log information about the scan configuration."""
        self.get_logger().info('--- Laser Scan Info ---')
        self.get_logger().info(f'Angle min: {math.degrees(msg.angle_min):.1f} deg')
        self.get_logger().info(f'Angle max: {math.degrees(msg.angle_max):.1f} deg')
        self.get_logger().info(f'Angle increment: {math.degrees(msg.angle_increment):.2f} deg')
        self.get_logger().info(f'Range min: {msg.range_min:.2f} m')
        self.get_logger().info(f'Range max: {msg.range_max:.2f} m')
        self.get_logger().info(f'Number of readings: {len(msg.ranges)}')
        self.get_logger().info('-----------------------')

    def analyze_scan(self):
        """
        Analyze the latest scan data and print distances.

        Called periodically by a timer (not for every scan).
        """
        if self.latest_scan_ is None:
            return

        scan = self.latest_scan_

        # Get distances in each direction
        front_dist = self.get_distance_at_angle(scan, self.FRONT_ANGLE)
        left_dist = self.get_distance_at_angle(scan, self.LEFT_ANGLE)
        back_dist = self.get_distance_at_angle(scan, self.BACK_ANGLE)
        right_dist = self.get_distance_at_angle(scan, self.RIGHT_ANGLE)

        # Find minimum distance overall
        min_dist, min_angle = self.get_minimum_distance(scan)

        # Print distances
        self.get_logger().info(
            f'Distances - Front: {front_dist:.2f}m, '
            f'Left: {left_dist:.2f}m, '
            f'Back: {back_dist:.2f}m, '
            f'Right: {right_dist:.2f}m'
        )
        self.get_logger().info(
            f'Closest obstacle: {min_dist:.2f}m at {min_angle:.0f} degrees'
        )

        # Check for warnings
        self.check_obstacle_warnings(scan)

    def get_distance_at_angle(self, scan, angle_degrees):
        """
        Get the distance reading at a specific angle.

        This function demonstrates how to map from an angle to
        an index in the ranges array.

        Args:
            scan: The LaserScan message
            angle_degrees: Angle in degrees (0 = front, 90 = left)

        Returns:
            Distance in meters, or inf if no valid reading

        LEARNING POINT: Index Calculation
        ----------------------------------
        To find the index for a specific angle:

        1. Convert desired angle to radians
        2. Calculate offset from angle_min
        3. Divide by angle_increment

        index = (desired_angle - angle_min) / angle_increment
        """
        # Convert degrees to radians
        angle_rad = math.radians(angle_degrees)

        # Handle angle wrapping (make sure it's positive)
        while angle_rad < scan.angle_min:
            angle_rad += 2 * math.pi
        while angle_rad > scan.angle_max:
            angle_rad -= 2 * math.pi

        # Calculate index
        index = int((angle_rad - scan.angle_min) / scan.angle_increment)

        # Clamp to valid range
        index = max(0, min(index, len(scan.ranges) - 1))

        # Get reading, handling invalid values
        distance = scan.ranges[index]

        return self.validate_range(distance, scan)

    def get_sector_min_distance(self, scan, center_angle_degrees, half_width_degrees=15):
        """
        Get the minimum distance within an angular sector.

        Instead of a single ray, this looks at a range of rays
        for more robust obstacle detection.

        Args:
            scan: The LaserScan message
            center_angle_degrees: Center of the sector (degrees)
            half_width_degrees: Half-width of sector (degrees)

        Returns:
            Minimum distance in the sector (meters)
        """
        min_dist = float('inf')

        for offset in range(-half_width_degrees, half_width_degrees + 1):
            angle = center_angle_degrees + offset
            dist = self.get_distance_at_angle(scan, angle)
            if dist < min_dist:
                min_dist = dist

        return min_dist

    def get_minimum_distance(self, scan):
        """
        Find the closest obstacle in any direction.

        Args:
            scan: The LaserScan message

        Returns:
            Tuple of (minimum_distance, angle_in_degrees)
        """
        min_dist = float('inf')
        min_angle = 0

        for i, distance in enumerate(scan.ranges):
            valid_dist = self.validate_range(distance, scan)

            if valid_dist < min_dist:
                min_dist = valid_dist
                # Convert index to angle
                angle_rad = scan.angle_min + i * scan.angle_increment
                min_angle = math.degrees(angle_rad)

        return min_dist, min_angle

    def validate_range(self, distance, scan):
        """
        Validate a range reading, handling inf and nan.

        LEARNING POINT: Invalid Range Values
        -------------------------------------
        LIDAR sensors return special values for invalid readings:

        - inf (infinity): No object detected (nothing within range_max)
        - nan (not a number): Invalid reading (sensor error)
        - < range_min: Too close to measure accurately

        Always check for these before using range data!

        Args:
            distance: Raw distance reading
            scan: The LaserScan message (for min/max validation)

        Returns:
            Valid distance, or inf if invalid
        """
        # Check for nan
        if math.isnan(distance):
            return float('inf')

        # Check for inf
        if math.isinf(distance):
            return float('inf')

        # Check range bounds
        if distance < scan.range_min or distance > scan.range_max:
            return float('inf')

        return distance

    def check_obstacle_warnings(self, scan):
        """
        Check for obstacles and log appropriate warnings.

        Uses the front sector for demonstration.
        """
        front_dist = self.get_sector_min_distance(
            scan,
            self.FRONT_ANGLE,
            self.SECTOR_HALF_WIDTH
        )

        if front_dist < self.DANGER_DISTANCE:
            self.get_logger().error(
                f'DANGER! Obstacle {front_dist:.2f}m ahead!'
            )
        elif front_dist < self.WARNING_DISTANCE:
            self.get_logger().warn(
                f'Warning: Obstacle {front_dist:.2f}m ahead'
            )

    # =========================================================================
    # EXERCISE METHODS
    # =========================================================================

    def detect_wall_ahead(self, scan, threshold=0.5):
        """
        EXERCISE: Detect if there's a wall directly ahead.

        Args:
            scan: LaserScan message
            threshold: Distance threshold (meters)

        Returns:
            True if wall detected, False otherwise

        Hint: Use get_sector_min_distance for robust detection
        """
        front_dist = self.get_sector_min_distance(scan, 0, 20)
        return front_dist < threshold

    def find_clear_direction(self, scan, threshold=1.0):
        """
        EXERCISE: Find a direction with no obstacles.

        Args:
            scan: LaserScan message
            threshold: Minimum clear distance (meters)

        Returns:
            Angle in degrees of clearest direction, or None

        Hint: Check multiple directions and find the one with
              the maximum distance
        """
        best_angle = None
        best_distance = 0

        # Check every 30 degrees
        for angle in range(0, 360, 30):
            dist = self.get_sector_min_distance(scan, angle, 15)
            if dist > best_distance:
                best_distance = dist
                best_angle = angle

        if best_distance > threshold:
            return best_angle
        return None


def main(args=None):
    """Main entry point."""
    rclpy.init(args=args)

    node = LaserScanReader()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().info('Shutting down...')
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
