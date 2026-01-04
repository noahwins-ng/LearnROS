#!/usr/bin/env python3
"""
Keyboard Teleop - Manual Robot Control
=======================================

Control your robot in real-time using keyboard keys!

CONTROLS:
    W / Up Arrow    : Move forward
    S / Down Arrow  : Move backward
    A / Left Arrow  : Turn left
    D / Right Arrow : Turn right
    Space           : Emergency stop
    Q               : Quit

    + / =           : Increase speed
    - / _           : Decrease speed

LEARNING OBJECTIVES:
- Handle real-time keyboard input
- Implement smooth velocity control
- Create a responsive robot interface
- Practice with Twist message publishing

RUN THIS NODE:
    ros2 run ros2_learning_bot keyboard_teleop

NOTE: This node requires a terminal that supports raw input.
      It won't work properly in some IDEs or over SSH without X forwarding.

EXERCISE:
    1. Add diagonal movement (W+A, W+D, etc.)
    2. Add a "turbo" mode when holding Shift
    3. Display current speed on screen
    4. Add gamepad/joystick support
"""

import sys
import termios
import tty
import select

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist


# =============================================================================
# KEY MAPPINGS
# =============================================================================
# These are the raw bytes received for different keys
# You can find these by running: python3 -c "import sys; print(sys.stdin.read(1))"

KEY_W = 'w'
KEY_A = 'a'
KEY_S = 's'
KEY_D = 'd'
KEY_Q = 'q'
KEY_SPACE = ' '
KEY_PLUS = '+'
KEY_EQUALS = '='
KEY_MINUS = '-'
KEY_UNDERSCORE = '_'

# Arrow keys send escape sequences
KEY_UP = '\x1b[A'
KEY_DOWN = '\x1b[B'
KEY_LEFT = '\x1b[D'
KEY_RIGHT = '\x1b[C'


class KeyboardTeleop(Node):
    """
    A node for controlling the robot with keyboard input.

    LEARNING POINT: Real-time Control
    ----------------------------------
    This node demonstrates "real-time" control - responding immediately
    to user input. Key concepts:

    1. Non-blocking input: We check for keys without waiting
    2. Continuous publishing: We send commands even when no key is pressed
    3. Smooth transitions: Speed changes gradually (optional)
    4. Emergency stop: Space key stops immediately

    For production robots, you'd also add:
    - Watchdog timer (stop if no commands received)
    - Velocity ramping (smooth acceleration)
    - Dead man's switch (must hold button to move)

    Attributes:
        velocity_publisher_: Publishes Twist to /cmd_vel
        linear_velocity_: Current linear velocity setting
        angular_velocity_: Current angular velocity setting
        current_linear_: What we're currently publishing (linear)
        current_angular_: What we're currently publishing (angular)
    """

    # -------------------------------------------------------------------------
    # Velocity Settings
    # -------------------------------------------------------------------------

    # Starting velocities
    DEFAULT_LINEAR_VELOCITY = 0.15   # m/s
    DEFAULT_ANGULAR_VELOCITY = 0.5   # rad/s

    # Velocity limits (TurtleBot3 Burger specs)
    MAX_LINEAR_VELOCITY = 0.22       # m/s
    MAX_ANGULAR_VELOCITY = 2.84      # rad/s
    MIN_VELOCITY = 0.01              # m/s or rad/s

    # Speed adjustment step
    VELOCITY_STEP = 0.02             # How much +/- changes speed

    def __init__(self):
        """Initialize the keyboard teleop node."""
        super().__init__('keyboard_teleop')

        # Create velocity publisher
        self.velocity_publisher_ = self.create_publisher(
            Twist,
            '/cmd_vel',
            10
        )

        # Velocity settings (can be adjusted with +/-)
        self.linear_velocity_ = self.DEFAULT_LINEAR_VELOCITY
        self.angular_velocity_ = self.DEFAULT_ANGULAR_VELOCITY

        # Current commanded velocities
        self.current_linear_ = 0.0
        self.current_angular_ = 0.0

        # Store original terminal settings
        self.old_settings_ = None

        self.get_logger().info('KeyboardTeleop started!')
        self.print_help()

    def print_help(self):
        """Print control instructions."""
        help_text = """
╔══════════════════════════════════════════════════════════════╗
║                    KEYBOARD TELEOP                            ║
╠══════════════════════════════════════════════════════════════╣
║  Movement:                                                    ║
║    W / ↑  : Forward          S / ↓  : Backward               ║
║    A / ←  : Turn Left        D / →  : Turn Right             ║
║                                                               ║
║  Speed Control:                                               ║
║    + / =  : Increase speed   - / _  : Decrease speed         ║
║                                                               ║
║  Other:                                                       ║
║    Space  : Emergency Stop   Q      : Quit                   ║
╠══════════════════════════════════════════════════════════════╣
║  Current Settings:                                            ║
║    Linear:  {linear:.2f} m/s    Angular: {angular:.2f} rad/s             ║
╚══════════════════════════════════════════════════════════════╝
        """.format(
            linear=self.linear_velocity_,
            angular=self.angular_velocity_
        )
        print(help_text)

    def get_key(self):
        """
        Get a single keypress from the terminal.

        This uses low-level terminal manipulation to read keys
        without waiting for Enter to be pressed.

        Returns:
            The key pressed, or None if no key available
        """
        # Check if input is available (non-blocking)
        if select.select([sys.stdin], [], [], 0.1)[0]:
            key = sys.stdin.read(1)

            # Handle escape sequences (arrow keys)
            if key == '\x1b':
                # Read the rest of the escape sequence
                key += sys.stdin.read(2)

            return key
        return None

    def process_key(self, key):
        """
        Process a keypress and update velocities.

        Args:
            key: The key that was pressed

        Returns:
            False if should quit, True otherwise
        """
        if key is None:
            # No key pressed - stop movement
            self.current_linear_ = 0.0
            self.current_angular_ = 0.0
            return True

        # Quit
        if key.lower() == KEY_Q:
            return False

        # Emergency stop
        if key == KEY_SPACE:
            self.current_linear_ = 0.0
            self.current_angular_ = 0.0
            self.get_logger().warn('EMERGENCY STOP!')
            return True

        # Movement keys
        if key.lower() == KEY_W or key == KEY_UP:
            self.current_linear_ = self.linear_velocity_
            self.current_angular_ = 0.0

        elif key.lower() == KEY_S or key == KEY_DOWN:
            self.current_linear_ = -self.linear_velocity_
            self.current_angular_ = 0.0

        elif key.lower() == KEY_A or key == KEY_LEFT:
            self.current_linear_ = 0.0
            self.current_angular_ = self.angular_velocity_

        elif key.lower() == KEY_D or key == KEY_RIGHT:
            self.current_linear_ = 0.0
            self.current_angular_ = -self.angular_velocity_

        # Speed adjustment
        elif key in (KEY_PLUS, KEY_EQUALS):
            self.increase_speed()

        elif key in (KEY_MINUS, KEY_UNDERSCORE):
            self.decrease_speed()

        return True

    def increase_speed(self):
        """Increase velocity settings."""
        self.linear_velocity_ = min(
            self.linear_velocity_ + self.VELOCITY_STEP,
            self.MAX_LINEAR_VELOCITY
        )
        self.angular_velocity_ = min(
            self.angular_velocity_ + self.VELOCITY_STEP,
            self.MAX_ANGULAR_VELOCITY
        )
        self.get_logger().info(
            f'Speed: linear={self.linear_velocity_:.2f} m/s, '
            f'angular={self.angular_velocity_:.2f} rad/s'
        )

    def decrease_speed(self):
        """Decrease velocity settings."""
        self.linear_velocity_ = max(
            self.linear_velocity_ - self.VELOCITY_STEP,
            self.MIN_VELOCITY
        )
        self.angular_velocity_ = max(
            self.angular_velocity_ - self.VELOCITY_STEP,
            self.MIN_VELOCITY
        )
        self.get_logger().info(
            f'Speed: linear={self.linear_velocity_:.2f} m/s, '
            f'angular={self.angular_velocity_:.2f} rad/s'
        )

    def publish_velocity(self):
        """Publish the current velocity command."""
        twist = Twist()
        twist.linear.x = self.current_linear_
        twist.angular.z = self.current_angular_
        self.velocity_publisher_.publish(twist)

    def run(self):
        """
        Main control loop.

        This sets up raw terminal mode, reads keys, and publishes
        velocity commands until the user quits.

        LEARNING POINT: Terminal Modes
        -------------------------------
        Normally, the terminal waits for Enter before sending input.
        We need "raw" mode to get individual keypresses immediately.

        We must restore the original settings when done, or the
        terminal will behave strangely!
        """
        # Save original terminal settings
        self.old_settings_ = termios.tcgetattr(sys.stdin)

        try:
            # Set terminal to raw mode (no line buffering)
            tty.setraw(sys.stdin.fileno())

            self.get_logger().info('Ready! Press Q to quit.')

            running = True
            while running and rclpy.ok():
                # Get keypress
                key = self.get_key()

                # Process key and check if we should continue
                running = self.process_key(key)

                # Publish velocity command
                self.publish_velocity()

                # Process ROS callbacks
                rclpy.spin_once(self, timeout_sec=0)

        except Exception as e:
            self.get_logger().error(f'Error: {e}')

        finally:
            # CRITICAL: Restore terminal settings!
            termios.tcsetattr(
                sys.stdin,
                termios.TCSADRAIN,
                self.old_settings_
            )

            # Stop the robot
            self.current_linear_ = 0.0
            self.current_angular_ = 0.0
            self.publish_velocity()

            self.get_logger().info('Keyboard teleop stopped.')


def main(args=None):
    """Main entry point for keyboard_teleop."""
    rclpy.init(args=args)

    node = KeyboardTeleop()

    try:
        node.run()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
