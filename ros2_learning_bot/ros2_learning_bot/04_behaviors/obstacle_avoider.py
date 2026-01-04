#!/usr/bin/env python3
"""
Obstacle Avoider - Reactive Navigation
=======================================

This node makes the robot navigate while avoiding obstacles.
It uses a reactive behavior approach - responding immediately
to sensor data without planning.

LEARNING OBJECTIVES:
- Implement reactive obstacle avoidance
- Use sensor zones for decision making
- Create a decision tree for robot behavior
- Handle edge cases (corners, narrow passages)

HOW IT WORKS:
    The laser scan is divided into zones:
    - FRONT: Directly ahead (danger zone)
    - LEFT: Left side of robot
    - RIGHT: Right side of robot

    Decision tree:
    1. If FRONT blocked -> Turn toward clearer side
    2. If LEFT blocked -> Turn right
    3. If RIGHT blocked -> Turn left
    4. If all clear -> Go forward
    5. If trapped -> Reverse and turn

RUN THIS NODE:
    ros2 launch ros2_learning_bot visualization.launch.py
    ros2 run ros2_learning_bot obstacle_avoider

EXERCISE:
    1. Add a BACK zone and reverse behavior
    2. Implement "wall hugging" (follow walls when near)
    3. Add speed adjustment based on obstacle proximity
    4. Create a "panic mode" when surrounded by obstacles
"""

import math
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import Twist

from ros2_learning_bot.utils.helpers import clamp


class ObstacleAvoider(Node):
    """
    A node that avoids obstacles using reactive control.

    LEARNING POINT: Reactive vs. Deliberative Control
    --------------------------------------------------
    Reactive control:
    - Responds immediately to sensor input
    - No planning or memory
    - Simple, fast, but can get stuck

    Deliberative control:
    - Creates plans based on world model
    - Uses memory of past observations
    - More intelligent, but slower and complex

    This node uses reactive control - good for simple environments
    and learning the basics!

    Zone-Based Approach:
    - Divide sensors into zones (regions)
    - Determine if each zone is "clear" or "blocked"
    - Use simple logic to decide action

    Attributes:
        scan_subscription_: Receives laser scan data
        velocity_publisher_: Publishes velocity commands
        latest_scan_: Most recent scan data
    """

    # -------------------------------------------------------------------------
    # Configuration
    # -------------------------------------------------------------------------

    # Speeds
    LINEAR_SPEED = 0.15         # Normal forward speed (m/s)
    ANGULAR_SPEED = 0.6         # Turn speed (rad/s)
    REVERSE_SPEED = -0.08       # Reverse speed (m/s)

    # Obstacle thresholds
    DANGER_DISTANCE = 0.35      # Stop if obstacle this close
    WARNING_DISTANCE = 0.6      # Start turning if obstacle this close
    SAFE_DISTANCE = 1.0         # All clear threshold

    # Zone definitions (angles in degrees)
    # These define the angular range for each zone
    FRONT_ZONE_HALF_WIDTH = 30  # Front zone is 60 degrees wide
    SIDE_ZONE_START = 30        # Side zones start at 30 degrees
    SIDE_ZONE_END = 90          # Side zones end at 90 degrees

    def __init__(self):
        """Initialize the obstacle avoider node."""
        super().__init__('obstacle_avoider')

        # Publisher for velocity commands
        self.velocity_publisher_ = self.create_publisher(
            Twist,
            '/cmd_vel',
            10
        )

        # Subscriber for laser scan
        self.scan_subscription_ = self.create_subscription(
            LaserScan,
            '/scan',
            self.scan_callback,
            10
        )

        # State
        self.latest_scan_ = None

        # Control loop at 10 Hz
        self.control_timer_ = self.create_timer(0.1, self.control_loop)

        # Stuck detection
        self.stuck_counter_ = 0
        self.STUCK_THRESHOLD = 20  # Iterations before declaring stuck

        self.get_logger().info('ObstacleAvoider started!')
        self.get_logger().info(f'Danger distance: {self.DANGER_DISTANCE}m')
        self.get_logger().info(f'Warning distance: {self.WARNING_DISTANCE}m')

    def scan_callback(self, msg):
        """Store latest laser scan."""
        self.latest_scan_ = msg

    def control_loop(self):
        """
        Main control loop - decide and execute avoidance behavior.

        LEARNING POINT: Decision Trees
        ------------------------------
        A decision tree is a simple way to make control decisions:

        if condition1:
            action1
        elif condition2:
            action2
        elif condition3:
            action3
        else:
            default_action

        For obstacle avoidance:
        1. Check FRONT zone first (highest priority)
        2. Then check LEFT and RIGHT
        3. Default to going forward
        """
        if self.latest_scan_ is None:
            return

        # Get zone distances
        zones = self.get_zone_distances()

        # Log current state
        self.get_logger().info(
            f'Zones - F:{zones["front"]:.2f}m, '
            f'L:{zones["left"]:.2f}m, '
            f'R:{zones["right"]:.2f}m',
            throttle_duration_sec=0.5
        )

        # Make decision and execute
        twist = self.decide_action(zones)
        self.velocity_publisher_.publish(twist)

    def get_zone_distances(self):
        """
        Calculate minimum distances in each sensor zone.

        LEARNING POINT: Sensor Zones
        ----------------------------
        Instead of using single laser readings, we look at
        "zones" - groups of readings covering an angular range.

        This is more robust because:
        - Single readings can be noisy
        - Objects may span multiple rays
        - We care about the overall situation, not exact angles

        For each zone, we take the MINIMUM distance - if anything
        in that zone is close, we consider it blocked.

        Returns:
            Dictionary with zone distances: front, left, right
        """
        scan = self.latest_scan_

        # Get readings for each zone
        front_dist = self.get_zone_min_distance(
            scan,
            -self.FRONT_ZONE_HALF_WIDTH,
            self.FRONT_ZONE_HALF_WIDTH
        )

        # Left zone: from SIDE_ZONE_START to SIDE_ZONE_END degrees
        left_dist = self.get_zone_min_distance(
            scan,
            self.SIDE_ZONE_START,
            self.SIDE_ZONE_END
        )

        # Right zone: from -SIDE_ZONE_END to -SIDE_ZONE_START degrees
        right_dist = self.get_zone_min_distance(
            scan,
            -self.SIDE_ZONE_END,
            -self.SIDE_ZONE_START
        )

        return {
            'front': front_dist,
            'left': left_dist,
            'right': right_dist,
        }

    def get_zone_min_distance(self, scan, start_angle_deg, end_angle_deg):
        """
        Get minimum distance within an angular zone.

        Args:
            scan: LaserScan message
            start_angle_deg: Start of zone (degrees, 0=front)
            end_angle_deg: End of zone (degrees)

        Returns:
            Minimum distance in the zone (meters)
        """
        min_dist = float('inf')

        # Convert to radians and indices
        start_rad = math.radians(start_angle_deg)
        end_rad = math.radians(end_angle_deg)

        # Calculate indices
        start_idx = int((start_rad - scan.angle_min) / scan.angle_increment)
        end_idx = int((end_rad - scan.angle_min) / scan.angle_increment)

        # Handle wraparound
        start_idx = start_idx % len(scan.ranges)
        end_idx = end_idx % len(scan.ranges)

        # Get minimum in range
        if start_idx <= end_idx:
            indices = range(start_idx, end_idx + 1)
        else:
            # Wraparound case
            indices = list(range(start_idx, len(scan.ranges))) + list(range(0, end_idx + 1))

        for i in indices:
            dist = scan.ranges[i]
            if not math.isnan(dist) and not math.isinf(dist):
                if scan.range_min <= dist <= scan.range_max:
                    min_dist = min(min_dist, dist)

        return min_dist

    def decide_action(self, zones):
        """
        Decide what action to take based on zone distances.

        LEARNING POINT: Priority-Based Decisions
        -----------------------------------------
        We check conditions in order of priority:
        1. Immediate danger (about to hit something)
        2. Warning (obstacle approaching)
        3. Normal navigation (all clear)

        The first matching condition wins.

        Args:
            zones: Dictionary of zone distances

        Returns:
            Twist message with velocity command
        """
        twist = Twist()

        front = zones['front']
        left = zones['left']
        right = zones['right']

        # =================================================================
        # Priority 1: DANGER - Obstacle very close in front
        # =================================================================
        if front < self.DANGER_DISTANCE:
            self.get_logger().warn('DANGER! Obstacle very close!')

            # Check if truly stuck (obstacles on all sides)
            if left < self.WARNING_DISTANCE and right < self.WARNING_DISTANCE:
                # Stuck! Reverse and turn
                self.get_logger().warn('Trapped! Reversing...')
                twist.linear.x = self.REVERSE_SPEED
                twist.angular.z = self.ANGULAR_SPEED  # Turn while reversing
                return twist

            # Turn toward clearer side
            if left > right:
                twist.angular.z = self.ANGULAR_SPEED  # Turn left
            else:
                twist.angular.z = -self.ANGULAR_SPEED  # Turn right
            return twist

        # =================================================================
        # Priority 2: WARNING - Obstacle approaching in front
        # =================================================================
        if front < self.WARNING_DISTANCE:
            self.get_logger().info('Warning: Obstacle ahead, turning...')

            # Slow down and turn toward clearer side
            twist.linear.x = self.LINEAR_SPEED * 0.5

            if left > right:
                twist.angular.z = self.ANGULAR_SPEED * 0.8
            else:
                twist.angular.z = -self.ANGULAR_SPEED * 0.8
            return twist

        # =================================================================
        # Priority 3: SIDE OBSTACLES - Obstacle on one side
        # =================================================================
        if left < self.WARNING_DISTANCE:
            # Obstacle on left - turn right slightly
            twist.linear.x = self.LINEAR_SPEED
            twist.angular.z = -self.ANGULAR_SPEED * 0.3
            return twist

        if right < self.WARNING_DISTANCE:
            # Obstacle on right - turn left slightly
            twist.linear.x = self.LINEAR_SPEED
            twist.angular.z = self.ANGULAR_SPEED * 0.3
            return twist

        # =================================================================
        # Priority 4: ALL CLEAR - No obstacles
        # =================================================================
        self.get_logger().info(
            'All clear! Moving forward.',
            throttle_duration_sec=1.0
        )
        twist.linear.x = self.LINEAR_SPEED
        twist.angular.z = 0.0

        return twist

    def stop(self):
        """Stop the robot."""
        self.velocity_publisher_.publish(Twist())


def main(args=None):
    """Main entry point."""
    rclpy.init(args=args)

    node = ObstacleAvoider()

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
