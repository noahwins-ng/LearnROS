#!/usr/bin/env python3
"""
Square Path - Drive the Robot in a Square Pattern
==================================================

This node makes the robot drive in a square pattern. It demonstrates
more complex state machine control with timing-based transitions.

LEARNING OBJECTIVES:
- Implement a multi-state behavior
- Use time-based movement control
- Understand the relationship between velocity, time, and distance
- Practice with state machines

HOW IT WORKS:
    For a square with 1 meter sides:
    1. Drive forward for (1.0m / velocity) seconds
    2. Turn 90 degrees (pi/2 radians / angular_velocity) seconds
    3. Repeat 4 times

RUN THIS NODE:
    ros2 launch ros2_learning_bot visualization.launch.py
    ros2 run ros2_learning_bot square_path

EXERCISE:
    1. Make the robot drive in a triangle (120 degree turns)
    2. Make the robot drive in a circle (constant forward + angular velocity)
    3. Make the square bigger/smaller using ROS parameters
    4. Add a "return to start" feature
"""

import math
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist


class SquarePath(Node):
    """
    A node that drives the robot in a square pattern.

    LEARNING POINT: Calculating Movement Times
    -------------------------------------------
    For time-based control (without odometry feedback):

    Distance = Velocity × Time
    Therefore: Time = Distance / Velocity

    For turning:
    Angle = Angular_Velocity × Time
    Therefore: Time = Angle / Angular_Velocity

    Example for 1 meter at 0.15 m/s:
    Time = 1.0 / 0.15 = 6.67 seconds

    Example for 90 degrees (π/2 rad) at 0.5 rad/s:
    Time = (π/2) / 0.5 = 3.14 seconds

    NOTE: This is "open loop" control - no feedback!
    Real robots use odometry for accuracy.

    Attributes:
        velocity_publisher_: Publisher for velocity commands
        timer_: Control loop timer
        state_: Current movement state
        side_count_: Number of sides completed
        state_start_time_: When current state started
    """

    # -------------------------------------------------------------------------
    # Square Configuration
    # -------------------------------------------------------------------------

    SIDE_LENGTH = 1.0           # Length of each side in meters
    LINEAR_VELOCITY = 0.15      # Forward speed (m/s)
    ANGULAR_VELOCITY = 0.5      # Turn speed (rad/s)
    TURN_ANGLE = math.pi / 2    # 90 degrees in radians

    # States
    STATE_DRIVE = 'drive'
    STATE_TURN = 'turn'
    STATE_COMPLETE = 'complete'

    SIDES_PER_SQUARE = 4        # A square has 4 sides

    def __init__(self):
        """
        Initialize the SquarePath node.

        Calculates the time needed for each movement based on
        velocity and desired distance/angle.
        """
        super().__init__('square_path')

        # Create velocity publisher
        self.velocity_publisher_ = self.create_publisher(
            Twist,
            '/cmd_vel',
            10
        )

        # Calculate movement times
        # Time = Distance / Velocity
        self.drive_time_ = self.SIDE_LENGTH / self.LINEAR_VELOCITY

        # Time = Angle / Angular Velocity
        self.turn_time_ = self.TURN_ANGLE / self.ANGULAR_VELOCITY

        # State machine variables
        self.state_ = self.STATE_DRIVE
        self.side_count_ = 0
        self.state_start_time_ = self.get_clock().now()

        # Control loop at 10 Hz
        self.timer_ = self.create_timer(0.1, self.control_loop)

        # Log configuration
        self.get_logger().info('SquarePath started!')
        self.get_logger().info(f'Square side length: {self.SIDE_LENGTH} m')
        self.get_logger().info(f'Drive time per side: {self.drive_time_:.2f} s')
        self.get_logger().info(f'Turn time (90 deg):  {self.turn_time_:.2f} s')
        self.get_logger().info('Robot will drive in a square pattern...')

    def control_loop(self):
        """
        Main control loop - implements the square-driving state machine.

        State transitions:
        DRIVE -> TURN -> DRIVE -> TURN -> ... -> COMPLETE

        After completing 4 sides, the robot stops.
        """
        if self.state_ == self.STATE_COMPLETE:
            self.stop()
            return

        # Calculate elapsed time in current state
        current_time = self.get_clock().now()
        elapsed = (current_time - self.state_start_time_).nanoseconds / 1e9

        if self.state_ == self.STATE_DRIVE:
            self.drive_forward()

            if elapsed >= self.drive_time_:
                self.side_count_ += 1
                self.get_logger().info(
                    f'Completed side {self.side_count_}/{self.SIDES_PER_SQUARE}'
                )

                if self.side_count_ >= self.SIDES_PER_SQUARE:
                    self.transition_to(self.STATE_COMPLETE)
                else:
                    self.transition_to(self.STATE_TURN)

        elif self.state_ == self.STATE_TURN:
            self.turn_left()

            if elapsed >= self.turn_time_:
                self.transition_to(self.STATE_DRIVE)

    def transition_to(self, new_state):
        """Change to a new state and reset the timer."""
        self.get_logger().info(f'Transition: {self.state_} -> {new_state}')
        self.state_ = new_state
        self.state_start_time_ = self.get_clock().now()

        if new_state == self.STATE_COMPLETE:
            self.get_logger().info('Square complete! Robot will stop.')

    def drive_forward(self):
        """Publish forward velocity command."""
        twist = Twist()
        twist.linear.x = self.LINEAR_VELOCITY
        self.velocity_publisher_.publish(twist)

    def turn_left(self):
        """Publish left turn velocity command."""
        twist = Twist()
        twist.angular.z = self.ANGULAR_VELOCITY
        self.velocity_publisher_.publish(twist)

    def stop(self):
        """Stop all robot movement."""
        twist = Twist()
        self.velocity_publisher_.publish(twist)


# =============================================================================
# EXERCISE: Triangle Path (Modify this class!)
# =============================================================================

class TrianglePath(Node):
    """
    EXERCISE: Make the robot drive in a triangle!

    Hints:
    - A triangle has 3 sides
    - Each turn is 120 degrees (2*pi/3 radians)
    - Copy the SquarePath structure and modify

    Try it yourself before looking at the solution!
    """

    # Change these values for a triangle
    SIDE_LENGTH = 1.0
    LINEAR_VELOCITY = 0.15
    ANGULAR_VELOCITY = 0.5
    TURN_ANGLE = 2 * math.pi / 3   # 120 degrees for equilateral triangle

    SIDES_PER_SHAPE = 3             # Triangle has 3 sides

    def __init__(self):
        super().__init__('triangle_path')

        self.velocity_publisher_ = self.create_publisher(Twist, '/cmd_vel', 10)

        self.drive_time_ = self.SIDE_LENGTH / self.LINEAR_VELOCITY
        self.turn_time_ = self.TURN_ANGLE / self.ANGULAR_VELOCITY

        self.state_ = 'drive'
        self.side_count_ = 0
        self.state_start_time_ = self.get_clock().now()

        self.timer_ = self.create_timer(0.1, self.control_loop)
        self.get_logger().info('TrianglePath started!')

    def control_loop(self):
        """Same logic as SquarePath, but with 3 sides."""
        if self.state_ == 'complete':
            self.stop()
            return

        elapsed = (self.get_clock().now() - self.state_start_time_).nanoseconds / 1e9

        if self.state_ == 'drive':
            twist = Twist()
            twist.linear.x = self.LINEAR_VELOCITY
            self.velocity_publisher_.publish(twist)

            if elapsed >= self.drive_time_:
                self.side_count_ += 1
                self.get_logger().info(f'Side {self.side_count_}/{self.SIDES_PER_SHAPE}')
                if self.side_count_ >= self.SIDES_PER_SHAPE:
                    self.state_ = 'complete'
                else:
                    self.state_ = 'turn'
                    self.state_start_time_ = self.get_clock().now()

        elif self.state_ == 'turn':
            twist = Twist()
            twist.angular.z = self.ANGULAR_VELOCITY
            self.velocity_publisher_.publish(twist)

            if elapsed >= self.turn_time_:
                self.state_ = 'drive'
                self.state_start_time_ = self.get_clock().now()

    def stop(self):
        self.velocity_publisher_.publish(Twist())


# =============================================================================
# EXERCISE: Circle Path
# =============================================================================

class CirclePath(Node):
    """
    EXERCISE: Make the robot drive in a circle!

    Hints:
    - Move forward AND turn at the same time
    - Radius = linear_velocity / angular_velocity
    - For a 1m radius circle at 0.15 m/s linear:
      angular = 0.15 / 1.0 = 0.15 rad/s

    Circumference = 2 * pi * radius
    Time for full circle = circumference / linear_velocity
    """

    CIRCLE_RADIUS = 1.0        # meters
    LINEAR_VELOCITY = 0.15     # m/s

    def __init__(self):
        super().__init__('circle_path')

        self.velocity_publisher_ = self.create_publisher(Twist, '/cmd_vel', 10)

        # Calculate angular velocity for desired radius
        # v = ω × r, so ω = v / r
        self.angular_velocity_ = self.LINEAR_VELOCITY / self.CIRCLE_RADIUS

        # Calculate time for one complete circle
        circumference = 2 * math.pi * self.CIRCLE_RADIUS
        self.circle_time_ = circumference / self.LINEAR_VELOCITY

        self.start_time_ = self.get_clock().now()
        self.complete_ = False

        self.timer_ = self.create_timer(0.1, self.control_loop)

        self.get_logger().info('CirclePath started!')
        self.get_logger().info(f'Radius: {self.CIRCLE_RADIUS} m')
        self.get_logger().info(f'Time for one circle: {self.circle_time_:.1f} s')

    def control_loop(self):
        if self.complete_:
            self.velocity_publisher_.publish(Twist())
            return

        elapsed = (self.get_clock().now() - self.start_time_).nanoseconds / 1e9

        if elapsed < self.circle_time_:
            twist = Twist()
            twist.linear.x = self.LINEAR_VELOCITY
            twist.angular.z = self.angular_velocity_
            self.velocity_publisher_.publish(twist)
        else:
            self.complete_ = True
            self.get_logger().info('Circle complete!')


def main(args=None):
    """
    Main entry point for square_path node.

    To run triangle or circle instead, modify this function:
    - node = TrianglePath()
    - node = CirclePath()
    """
    rclpy.init(args=args)

    node = SquarePath()
    # node = TrianglePath()  # Uncomment to try triangle
    # node = CirclePath()    # Uncomment to try circle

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
