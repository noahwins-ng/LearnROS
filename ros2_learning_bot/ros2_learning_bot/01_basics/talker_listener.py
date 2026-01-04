#!/usr/bin/env python3
"""
Talker-Listener - Combined Publisher and Subscriber in One Node
================================================================

This node demonstrates how a single node can both publish AND subscribe
to topics. It listens on /input and echoes messages to /output.

This pattern is common in ROS2 for:
- Data processing nodes (receive data, process it, publish results)
- Relay nodes (forward messages between topics)
- Filter nodes (receive all messages, publish only some)

LEARNING OBJECTIVES:
- Combine publishers and subscribers in one node
- Understand data flow through nodes
- Learn about topic remapping

RUN THIS NODE:
    ros2 run ros2_learning_bot talker_listener

TEST IT:
    # In another terminal, publish to /input:
    ros2 topic pub /input std_msgs/msg/String "data: 'Hello from terminal'"

    # In another terminal, listen to /output:
    ros2 topic echo /output

EXERCISE:
    1. Modify the echo to add a prefix: "[Echo] " + original message
    2. Add a counter showing how many messages have been echoed
    3. Filter messages - only echo if message contains certain word
"""

import rclpy
from rclpy.node import Node
from std_msgs.msg import String


class TalkerListener(Node):
    """
    A node that listens on one topic and echoes to another.

    This demonstrates the common pattern of:
    Receive -> Process -> Publish

    In real robots, this pattern is used for:
    - Sensor processing (raw sensor -> processed data)
    - Coordinate transforms (local coordinates -> global coordinates)
    - Data filtering (all messages -> filtered messages)

    Attributes:
        subscriber_: Receives messages from /input
        publisher_:  Sends messages to /output
        echo_count_: Tracks number of messages processed
    """

    # Topic names - easy to modify or remap
    INPUT_TOPIC = '/input'
    OUTPUT_TOPIC = '/output'
    QUEUE_SIZE = 10

    def __init__(self):
        """
        Initialize the TalkerListener node with both publisher and subscriber.

        LEARNING POINT: Multiple Publishers/Subscribers
        ------------------------------------------------
        A single node can have:
        - Multiple publishers (to different topics)
        - Multiple subscribers (from different topics)
        - Any combination of both

        This is common! For example, a robot controller might:
        - Subscribe to /cmd_vel (velocity commands)
        - Subscribe to /odom (position feedback)
        - Publish to /motor_left (left motor commands)
        - Publish to /motor_right (right motor commands)
        """
        super().__init__('talker_listener')

        # Create the subscriber FIRST (so we're ready to receive)
        self.subscriber_ = self.create_subscription(
            String,
            self.INPUT_TOPIC,
            self.listener_callback,
            self.QUEUE_SIZE
        )

        # Create the publisher
        self.publisher_ = self.create_publisher(
            String,
            self.OUTPUT_TOPIC,
            self.QUEUE_SIZE
        )

        # Track how many messages we've processed
        self.echo_count_ = 0

        self.get_logger().info(
            f'TalkerListener started!'
        )
        self.get_logger().info(
            f'  Listening on: {self.INPUT_TOPIC}'
        )
        self.get_logger().info(
            f'  Publishing to: {self.OUTPUT_TOPIC}'
        )
        self.get_logger().info('')
        self.get_logger().info('Try: ros2 topic pub /input std_msgs/msg/String "data: \'test\'"')

    def listener_callback(self, msg):
        """
        Process received messages and echo them to the output topic.

        This callback:
        1. Receives a message from /input
        2. Processes it (in this case, just adds "Echo: " prefix)
        3. Publishes the result to /output

        LEARNING POINT: Data Flow
        -------------------------
        This is the fundamental pattern for ROS2 data processing:

            /input -> [This Node] -> /output

        You can chain nodes together:

            /raw_data -> [Filter] -> /filtered -> [Process] -> /result

        Args:
            msg: The received String message
        """
        self.echo_count_ += 1

        # Log that we received something
        self.get_logger().info(f'Received: "{msg.data}"')

        # Create output message with processing
        # Here we just add a prefix, but you could do anything!
        output_msg = String()
        output_msg.data = f'[Echo #{self.echo_count_}] {msg.data}'

        # Publish the processed message
        self.publisher_.publish(output_msg)

        self.get_logger().info(f'Published: "{output_msg.data}"')

    # =========================================================================
    # EXERCISE: Add More Processing Methods
    # =========================================================================

    def process_with_filter(self, msg, keyword='robot'):
        """
        EXERCISE: Only echo messages containing a keyword.

        Usage: Replace listener_callback's publishing logic with this.

        Args:
            msg: Input message
            keyword: Only echo if message contains this word

        Example:
            >>> # In listener_callback:
            >>> if self.process_with_filter(msg, 'hello'):
            ...     # Publish the message
        """
        return keyword.lower() in msg.data.lower()

    def process_to_uppercase(self, text):
        """
        EXERCISE: Convert message to uppercase.

        Example modification for listener_callback:
            output_msg.data = self.process_to_uppercase(msg.data)
        """
        return text.upper()

    def process_reverse(self, text):
        """
        EXERCISE: Reverse the message text.

        Example modification for listener_callback:
            output_msg.data = self.process_reverse(msg.data)
        """
        return text[::-1]


def main(args=None):
    """
    Main entry point for the talker_listener node.

    LEARNING POINT: Topic Remapping
    --------------------------------
    You can change topic names at runtime using remapping:

        ros2 run ros2_learning_bot talker_listener --ros-args \\
            -r /input:=/chatter \\
            -r /output:=/echo

    This connects /chatter -> TalkerListener -> /echo

    Remapping is powerful because it lets you connect nodes without
    modifying their source code. This is key to ROS2's flexibility!

    Args:
        args: Command-line arguments
    """
    rclpy.init(args=args)

    node = TalkerListener()

    try:
        rclpy.spin(node)

    except KeyboardInterrupt:
        node.get_logger().info('Shutting down...')

    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
