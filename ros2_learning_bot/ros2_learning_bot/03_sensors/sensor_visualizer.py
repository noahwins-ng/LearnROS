#!/usr/bin/env python3
"""
Sensor Visualizer - Display Data in RViz
=========================================

This node creates visual markers for RViz to help you understand
sensor data and robot behavior. Great for debugging!

LEARNING OBJECTIVES:
- Create visualization markers for RViz
- Understand different marker types
- Visualize laser scan data
- Display robot path history
- Color-code information for quick understanding

MARKER TYPES DEMONSTRATED:
- SPHERE: Point locations
- CUBE: Obstacle representations
- ARROW: Direction indicators
- LINE_STRIP: Path history
- POINTS: Laser scan visualization

RUN THIS NODE:
    ros2 launch ros2_learning_bot visualization.launch.py
    ros2 run ros2_learning_bot sensor_visualizer

VIEW IN RVIZ:
    Add MarkerArray display subscribing to /visualization_marker_array

EXERCISE:
    1. Add different colored markers for obstacle distances
    2. Visualize the robot's field of view
    3. Show velocity as an arrow
    4. Create a danger zone visualization
"""

import math
import rclpy
from rclpy.node import Node
from rclpy.duration import Duration

from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan
from visualization_msgs.msg import Marker, MarkerArray
from geometry_msgs.msg import Point
from std_msgs.msg import ColorRGBA

from ros2_learning_bot.utils.robot_state import RobotState


class SensorVisualizer(Node):
    """
    A node that creates RViz markers for sensor visualization.

    LEARNING POINT: RViz Markers
    ----------------------------
    Markers are visual elements you can add to RViz. They're great for:
    - Debugging (see what your robot "sees")
    - Understanding algorithms (visualize decision making)
    - Communication (show results to others)

    Key marker properties:
    - type: SPHERE, CUBE, ARROW, LINE_STRIP, POINTS, etc.
    - header.frame_id: Coordinate frame (usually "odom" or "base_link")
    - id: Unique identifier (same id = update existing marker)
    - action: ADD, DELETE, DELETEALL
    - pose: Position and orientation
    - scale: Size (x, y, z)
    - color: RGBA color (values 0-1)
    - lifetime: How long marker exists (0 = forever)

    Attributes:
        marker_publisher_: Publishes MarkerArray to /visualization_marker_array
        robot_state_: Tracks robot position from odometry
        path_points_: List of points for path visualization
    """

    # Marker IDs (keep them unique!)
    MARKER_ID_PATH = 0
    MARKER_ID_POSITION = 1
    MARKER_ID_HEADING = 2
    MARKER_ID_OBSTACLES_START = 100  # Range 100-199 for obstacles

    # Visualization settings
    PATH_MAX_POINTS = 500
    OBSTACLE_MARKER_SIZE = 0.1

    def __init__(self):
        """Initialize the sensor visualizer node."""
        super().__init__('sensor_visualizer')

        # Publisher for visualization markers
        self.marker_publisher_ = self.create_publisher(
            MarkerArray,
            '/visualization_marker_array',
            10
        )

        # Subscribe to odometry
        self.odom_subscription_ = self.create_subscription(
            Odometry,
            '/odom',
            self.odom_callback,
            10
        )

        # Subscribe to laser scan
        self.scan_subscription_ = self.create_subscription(
            LaserScan,
            '/scan',
            self.scan_callback,
            10
        )

        # Robot state tracking
        self.robot_state_ = RobotState()

        # Path history for visualization
        self.path_points_ = []

        # Visualization update timer (10 Hz is plenty for visualization)
        self.viz_timer_ = self.create_timer(0.1, self.publish_markers)

        # Latest scan data
        self.latest_scan_ = None

        self.get_logger().info('SensorVisualizer started!')
        self.get_logger().info('Add MarkerArray display in RViz, topic: /visualization_marker_array')

    def odom_callback(self, msg):
        """Store odometry data for visualization."""
        self.robot_state_.update_from_odometry(msg)

        # Add to path (only if moved significantly)
        current_pos = (self.robot_state_.x, self.robot_state_.y)
        if len(self.path_points_) == 0:
            self.path_points_.append(current_pos)
        else:
            last_pos = self.path_points_[-1]
            dist = math.sqrt(
                (current_pos[0] - last_pos[0])**2 +
                (current_pos[1] - last_pos[1])**2
            )
            if dist > 0.05:  # Only add if moved 5cm
                self.path_points_.append(current_pos)

                # Limit path length
                if len(self.path_points_) > self.PATH_MAX_POINTS:
                    self.path_points_.pop(0)

    def scan_callback(self, msg):
        """Store laser scan data for visualization."""
        self.latest_scan_ = msg

    def publish_markers(self):
        """Create and publish all visualization markers."""
        marker_array = MarkerArray()

        # Add path visualization
        path_marker = self.create_path_marker()
        if path_marker:
            marker_array.markers.append(path_marker)

        # Add robot position marker
        position_marker = self.create_position_marker()
        if position_marker:
            marker_array.markers.append(position_marker)

        # Add heading arrow
        heading_marker = self.create_heading_marker()
        if heading_marker:
            marker_array.markers.append(heading_marker)

        # Add obstacle markers from laser scan
        obstacle_markers = self.create_obstacle_markers()
        marker_array.markers.extend(obstacle_markers)

        # Publish all markers
        if marker_array.markers:
            self.marker_publisher_.publish(marker_array)

    def create_path_marker(self):
        """
        Create a LINE_STRIP marker showing the robot's path.

        LEARNING POINT: LINE_STRIP Markers
        -----------------------------------
        LINE_STRIP connects a series of points with lines.
        Perfect for showing paths, trajectories, or boundaries.

        For LINE_STRIP:
        - scale.x = line width
        - points[] = list of Point messages
        - color affects the whole line

        Returns:
            Marker for the path, or None if not enough points
        """
        if len(self.path_points_) < 2:
            return None

        marker = Marker()

        # Header
        marker.header.frame_id = 'odom'
        marker.header.stamp = self.get_clock().now().to_msg()

        # Identity
        marker.ns = 'path'
        marker.id = self.MARKER_ID_PATH
        marker.type = Marker.LINE_STRIP
        marker.action = Marker.ADD

        # Position (line strip is in world coordinates)
        marker.pose.orientation.w = 1.0

        # Line width
        marker.scale.x = 0.02  # 2cm wide line

        # Color: green path
        marker.color = ColorRGBA(r=0.0, g=0.8, b=0.2, a=0.8)

        # Points
        for x, y in self.path_points_:
            point = Point()
            point.x = x
            point.y = y
            point.z = 0.02  # Slightly above ground
            marker.points.append(point)

        # Lifetime (0 = forever, but we update frequently anyway)
        marker.lifetime = Duration(seconds=0.5).to_msg()

        return marker

    def create_position_marker(self):
        """
        Create a SPHERE marker at the robot's current position.

        LEARNING POINT: SPHERE Markers
        -------------------------------
        SPHERE markers are great for showing point locations.

        For SPHERE:
        - scale.x, scale.y, scale.z = diameter in each axis
        - pose.position = center of sphere

        Returns:
            Marker for current position
        """
        marker = Marker()

        marker.header.frame_id = 'odom'
        marker.header.stamp = self.get_clock().now().to_msg()

        marker.ns = 'position'
        marker.id = self.MARKER_ID_POSITION
        marker.type = Marker.SPHERE
        marker.action = Marker.ADD

        # Position
        marker.pose.position.x = self.robot_state_.x
        marker.pose.position.y = self.robot_state_.y
        marker.pose.position.z = 0.1  # Above ground

        marker.pose.orientation.w = 1.0

        # Size: 15cm sphere
        marker.scale.x = 0.15
        marker.scale.y = 0.15
        marker.scale.z = 0.15

        # Color: blue
        marker.color = ColorRGBA(r=0.2, g=0.4, b=1.0, a=0.9)

        marker.lifetime = Duration(seconds=0.5).to_msg()

        return marker

    def create_heading_marker(self):
        """
        Create an ARROW marker showing the robot's heading direction.

        LEARNING POINT: ARROW Markers
        ------------------------------
        ARROW markers show direction. Great for velocities, headings,
        or force vectors.

        For ARROW:
        - scale.x = shaft length (or use points[])
        - scale.y = shaft diameter
        - scale.z = head diameter
        - OR use points[0] = start, points[1] = end

        Returns:
            Marker for heading direction
        """
        marker = Marker()

        marker.header.frame_id = 'odom'
        marker.header.stamp = self.get_clock().now().to_msg()

        marker.ns = 'heading'
        marker.id = self.MARKER_ID_HEADING
        marker.type = Marker.ARROW
        marker.action = Marker.ADD

        # Start point at robot
        start = Point()
        start.x = self.robot_state_.x
        start.y = self.robot_state_.y
        start.z = 0.1

        # End point in heading direction
        arrow_length = 0.3
        end = Point()
        end.x = start.x + arrow_length * math.cos(self.robot_state_.yaw)
        end.y = start.y + arrow_length * math.sin(self.robot_state_.yaw)
        end.z = 0.1

        marker.points = [start, end]

        # Arrow size
        marker.scale.x = 0.05  # Shaft diameter
        marker.scale.y = 0.08  # Head diameter
        marker.scale.z = 0.08  # Head length

        # Color: yellow
        marker.color = ColorRGBA(r=1.0, g=0.9, b=0.0, a=0.9)

        marker.lifetime = Duration(seconds=0.5).to_msg()

        return marker

    def create_obstacle_markers(self):
        """
        Create CUBE markers for obstacles detected by laser scan.

        LEARNING POINT: Multiple Markers
        ---------------------------------
        For multiple similar markers (like obstacles), give each
        a unique ID within the same namespace. This allows RViz
        to track and update them efficiently.

        Returns:
            List of Marker objects for obstacles
        """
        markers = []

        if self.latest_scan_ is None:
            return markers

        scan = self.latest_scan_
        obstacle_id = self.MARKER_ID_OBSTACLES_START

        # Sample every 10 degrees
        num_samples = len(scan.ranges)
        sample_step = max(1, num_samples // 36)  # ~10 degree spacing

        for i in range(0, num_samples, sample_step):
            distance = scan.ranges[i]

            # Skip invalid readings
            if math.isnan(distance) or math.isinf(distance):
                continue
            if distance < scan.range_min or distance > scan.range_max:
                continue
            if distance > 2.0:  # Only show nearby obstacles
                continue

            # Calculate obstacle position in odom frame
            angle = scan.angle_min + i * scan.angle_increment
            world_angle = angle + self.robot_state_.yaw

            obs_x = self.robot_state_.x + distance * math.cos(world_angle)
            obs_y = self.robot_state_.y + distance * math.sin(world_angle)

            # Create marker
            marker = Marker()

            marker.header.frame_id = 'odom'
            marker.header.stamp = self.get_clock().now().to_msg()

            marker.ns = 'obstacles'
            marker.id = obstacle_id
            obstacle_id += 1

            marker.type = Marker.CUBE
            marker.action = Marker.ADD

            marker.pose.position.x = obs_x
            marker.pose.position.y = obs_y
            marker.pose.position.z = 0.05
            marker.pose.orientation.w = 1.0

            # Size based on distance
            size = self.OBSTACLE_MARKER_SIZE
            marker.scale.x = size
            marker.scale.y = size
            marker.scale.z = size

            # Color based on distance (red = close, green = far)
            ratio = min(1.0, distance / 1.5)
            marker.color = ColorRGBA(
                r=1.0 - ratio,  # More red when close
                g=ratio,        # More green when far
                b=0.0,
                a=0.7
            )

            marker.lifetime = Duration(seconds=0.3).to_msg()

            markers.append(marker)

        return markers

    # =========================================================================
    # EXERCISE METHODS
    # =========================================================================

    def create_fov_marker(self, fov_degrees=60, range_meters=2.0):
        """
        EXERCISE: Create a marker showing the robot's field of view.

        A cone or wedge shape emanating from the robot showing
        what the front sensors can see.

        Args:
            fov_degrees: Field of view width
            range_meters: How far the FOV extends

        Returns:
            Marker for field of view

        Hints:
        - Use Marker.TRIANGLE_LIST or LINE_STRIP
        - Create points at robot, left edge, right edge
        - Color semi-transparent
        """
        # Your implementation here!
        pass

    def create_velocity_arrow(self):
        """
        EXERCISE: Create an arrow showing the robot's velocity.

        Longer arrow = faster movement.

        Returns:
            Marker for velocity arrow

        Hints:
        - Use robot_state_.linear_velocity
        - Scale arrow length by velocity
        - Different color than heading arrow
        """
        # Your implementation here!
        pass


def main(args=None):
    """Main entry point."""
    rclpy.init(args=args)

    node = SensorVisualizer()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().info('Shutting down...')
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
