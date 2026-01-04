#!/usr/bin/env python3
"""
Simple Mover - Learn to Control Robot Movement
===============================================

This node teaches you how to make a robot move using velocity commands.
It demonstrates basic movements: forward, backward, turn left, turn right.

LEARNING OBJECTIVES:
- Understand the Twist message (velocity commands)
- Learn about linear vs angular velocity
- See how /cmd_vel controls the robot
- Practice with different movement patterns

RUN THIS NODE:
    # First, start the simulation (Gazebo)
    ros2 launch ros2_learning_bot visualization.launch.py

    # Then run this node:
    ros2 run ros2_learning_bot simple_mover

WHAT TO WATCH:
    The robot will move forward, stop, turn, stop, and repeat.
    Watch the /cmd_vel topic: ros2 topic echo /cmd_vel

EXERCISE:
    1. Change the linear velocity to make the robot faster/slower
    2. Change the angular velocity to make turns sharper
    3. Create a new movement pattern (e.g., zig-zag)
"""

import rclpy
from rclpy.node import Node

# geometry_msgs contains messages for positions, velocities, etc.
# Twist is the standard message for velocity commands
from geometry_msgs.msg import Twist


class SimpleMover(Node):
    """
    A node that demonstrates basic robot movement commands.

    The robot will cycle through different movements:
    1. Move forward for 2 seconds
    2. Stop for 1 second
    3. Turn left for 2 seconds
    4. Stop for 1 second
    5. Repeat

    LEARNING POINT: The /cmd_vel Topic
    -----------------------------------
    /cmd_vel (command velocity) is THE standard topic for robot velocity
    commands in ROS. Almost every mobile robot uses this topic.

    The Twist message has two parts:
    - linear:  Movement along axes (x=forward, y=strafe, z=up)
    - angular: Rotation around axes (x=roll, y=pitch, z=yaw)

    For differential drive robots (like TurtleBot):
    - Only linear.x (forward/backward) is used
    - Only angular.z (turn left/right) is used
    - Other values are ignored

    Attributes:
        velocity_publisher_: Publishes Twist messages to /cmd_vel
        timer_: Calls our movement function periodically
        current_state_: Tracks what movement we're doing
        state_start_time_: When the current movement started
    """

    # -------------------------------------------------------------------------
    # Movement Configuration
    # -------------------------------------------------------------------------
    # Velocities - adjust these to change robot speed
    # TurtleBot3 limits: linear ≤ 0.22 m/s, angular ≤ 2.84 rad/s

    LINEAR_VELOCITY = 0.15      # meters per second (forward speed)
    ANGULAR_VELOCITY = 0.5      # radians per second (turn speed)

    # Timing - how long each movement lasts
    FORWARD_DURATION = 2.0      # seconds to move forward
    TURN_DURATION = 2.0         # seconds to turn
    STOP_DURATION = 1.0         # seconds to pause between moves

    # Movement states
    STATE_FORWARD = 'forward'
    STATE_TURN = 'turn'
    STATE_STOP_AFTER_FORWARD = 'stop_after_forward'
    STATE_STOP_AFTER_TURN = 'stop_after_turn'

    def __init__(self):
        """
        Initialize the SimpleMover node.

        We create:
        1. A publisher for velocity commands
        2. A timer to update movement at 10 Hz
        3. State variables to track our movement sequence
        """
        super().__init__('simple_mover')

        # =====================================================================
        # LEARNING POINT: Publishing Twist Messages
        # =====================================================================
        # The Twist message type is from geometry_msgs.
        # It's used for velocity commands because velocity is a "twist" -
        # a combination of linear and angular motion.
        #
        # Topic: /cmd_vel
        # - 'cmd' = command
        # - 'vel' = velocity
        #
        # This is the standard topic name - don't change it unless remapping!
        # =====================================================================

        self.velocity_publisher_ = self.create_publisher(
            Twist,          # Message type for velocities
            '/cmd_vel',     # Standard velocity command topic
            10              # Queue size
        )

        # State machine variables
        self.current_state_ = self.STATE_FORWARD
        self.state_start_time_ = self.get_clock().now()

        # Create timer that calls our control function at 10 Hz
        # 10 Hz is common for robot control (not too fast, not too slow)
        self.timer_ = self.create_timer(0.1, self.control_loop)

        self.get_logger().info('SimpleMover started!')
        self.get_logger().info(f'Linear velocity:  {self.LINEAR_VELOCITY} m/s')
        self.get_logger().info(f'Angular velocity: {self.ANGULAR_VELOCITY} rad/s')
        self.get_logger().info('Watch the robot move in patterns!')

    def control_loop(self):
        """
        Main control loop - called 10 times per second.

        This implements a simple state machine:
        FORWARD -> STOP -> TURN -> STOP -> FORWARD -> ...

        LEARNING POINT: State Machines for Robot Control
        -------------------------------------------------
        State machines are a clean way to implement robot behaviors.
        Each state does one thing, and we transition between states
        based on conditions (usually time or sensor data).

        Benefits:
        - Easy to understand and debug
        - Each state is independent
        - Easy to add new behaviors

        Alternative approaches:
        - Behavior trees (more complex)
        - FSM (Finite State Machine) libraries
        - Action servers (for complex sequences)
        """
        # Calculate how long we've been in the current state
        current_time = self.get_clock().now()
        elapsed = (current_time - self.state_start_time_).nanoseconds / 1e9

        # Execute current state and check for transitions
        if self.current_state_ == self.STATE_FORWARD:
            self.move_forward()
            if elapsed >= self.FORWARD_DURATION:
                self.transition_to(self.STATE_STOP_AFTER_FORWARD)

        elif self.current_state_ == self.STATE_STOP_AFTER_FORWARD:
            self.stop()
            if elapsed >= self.STOP_DURATION:
                self.transition_to(self.STATE_TURN)

        elif self.current_state_ == self.STATE_TURN:
            self.turn_left()
            if elapsed >= self.TURN_DURATION:
                self.transition_to(self.STATE_STOP_AFTER_TURN)

        elif self.current_state_ == self.STATE_STOP_AFTER_TURN:
            self.stop()
            if elapsed >= self.STOP_DURATION:
                self.transition_to(self.STATE_FORWARD)

    def transition_to(self, new_state):
        """
        Transition to a new movement state.

        Args:
            new_state: The state to transition to
        """
        self.get_logger().info(f'State: {self.current_state_} -> {new_state}')
        self.current_state_ = new_state
        self.state_start_time_ = self.get_clock().now()

    # =========================================================================
    # MOVEMENT METHODS
    # =========================================================================

    def move_forward(self):
        """
        Command the robot to move forward.

        LEARNING POINT: Twist Message Structure
        ----------------------------------------
        twist.linear.x  = forward/backward velocity (+ = forward)
        twist.linear.y  = left/right strafe (usually 0 for diff drive)
        twist.linear.z  = up/down (usually 0 for ground robots)

        twist.angular.x = roll rate (usually 0)
        twist.angular.y = pitch rate (usually 0)
        twist.angular.z = yaw rate (+ = turn left, - = turn right)
        """
        twist = Twist()
        twist.linear.x = self.LINEAR_VELOCITY
        twist.angular.z = 0.0
        self.velocity_publisher_.publish(twist)

    def move_backward(self):
        """
        Command the robot to move backward.

        Negative linear.x means backward motion.
        """
        twist = Twist()
        twist.linear.x = -self.LINEAR_VELOCITY
        twist.angular.z = 0.0
        self.velocity_publisher_.publish(twist)

    def turn_left(self):
        """
        Command the robot to turn left (counter-clockwise).

        LEARNING POINT: Angular Velocity Direction
        -------------------------------------------
        In ROS, positive angular.z = counter-clockwise (turn left)
        This follows the "right-hand rule" in mathematics.

        Imagine looking down at the robot from above:
        - Positive angular.z spins counter-clockwise
        - Negative angular.z spins clockwise
        """
        twist = Twist()
        twist.linear.x = 0.0
        twist.angular.z = self.ANGULAR_VELOCITY
        self.velocity_publisher_.publish(twist)

    def turn_right(self):
        """
        Command the robot to turn right (clockwise).

        Negative angular.z means clockwise rotation.
        """
        twist = Twist()
        twist.linear.x = 0.0
        twist.angular.z = -self.ANGULAR_VELOCITY
        self.velocity_publisher_.publish(twist)

    def stop(self):
        """
        Command the robot to stop all movement.

        IMPORTANT: Always send stop commands when you want the robot to stop!
        The robot will continue with the last velocity it received until
        it gets a new command. This is both a feature and a danger!

        Safety tip: Always stop the robot before exiting a program.
        """
        twist = Twist()
        twist.linear.x = 0.0
        twist.angular.z = 0.0
        self.velocity_publisher_.publish(twist)

    def move_arc(self, linear_vel, angular_vel):
        """
        Move in an arc (forward while turning).

        This is useful for smooth curved paths instead of
        stopping to turn.

        Args:
            linear_vel:  Forward velocity (m/s)
            angular_vel: Turn velocity (rad/s)

        Example:
            # Gentle curve to the left
            self.move_arc(0.15, 0.3)
        """
        twist = Twist()
        twist.linear.x = linear_vel
        twist.angular.z = angular_vel
        self.velocity_publisher_.publish(twist)


def main(args=None):
    """
    Main entry point.

    IMPORTANT: We send a stop command before shutting down!
    This is crucial - without it, the robot might continue moving.
    """
    rclpy.init(args=args)

    node = SimpleMover()

    try:
        rclpy.spin(node)

    except KeyboardInterrupt:
        node.get_logger().info('Stopping robot...')
        # CRITICAL: Stop the robot before exiting!
        node.stop()

    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
