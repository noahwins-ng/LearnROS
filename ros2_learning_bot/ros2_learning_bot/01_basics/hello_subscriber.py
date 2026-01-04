#!/usr/bin/env python3
"""
Hello Subscriber - Your First ROS2 Subscriber Node
===================================================

This node subscribes to the /chatter topic and prints any messages it receives.
Run this alongside hello_publisher to see the messages flow!

LEARNING OBJECTIVES:
- Understand how to create a ROS2 subscriber
- Learn about callback functions for message processing
- See how publishers and subscribers communicate

RUN THIS NODE:
    ros2 run ros2_learning_bot hello_subscriber

FIRST, START THE PUBLISHER:
    ros2 run ros2_learning_bot hello_publisher

EXERCISE:
    1. Count how many messages you've received and print the count
    2. Only print every 5th message
    3. Calculate and display the time between messages
"""

import rclpy
from rclpy.node import Node
from std_msgs.msg import String


class HelloSubscriber(Node):
    """
    A simple subscriber node that receives and displays messages.

    This node demonstrates:
    - Creating a subscription to a topic
    - Processing incoming messages in a callback
    - Using the ROS2 logging system

    Attributes:
        subscription_: The subscription object that receives messages
        message_count_: Counter for received messages (for exercises)
    """

    # -------------------------------------------------------------------------
    # Node Configuration
    # -------------------------------------------------------------------------
    TOPIC_NAME = '/chatter'   # Must match the publisher's topic!
    QUEUE_SIZE = 10           # Message buffer size

    def __init__(self):
        """
        Initialize the HelloSubscriber node.

        Here we create a subscription to the /chatter topic. Whenever
        a message arrives on that topic, our listener_callback() function
        will be called automatically with the message.

        LEARNING POINT: Subscriptions
        ------------------------------
        A subscription connects your node to a topic. When any publisher
        sends a message to that topic, your callback function receives it.

        Multiple nodes can subscribe to the same topic - they all receive
        the same messages. This is the "publish-subscribe" pattern.
        """
        super().__init__('hello_subscriber')

        # =====================================================================
        # LEARNING POINT: Creating a Subscription
        # =====================================================================
        # create_subscription() takes four arguments:
        # 1. Message type (String) - What kind of messages to expect
        # 2. Topic name ('/chatter') - Which topic to listen to
        # 3. Callback function (self.listener_callback) - What to do with messages
        # 4. Queue size (10) - How many messages to buffer
        #
        # IMPORTANT: The message type and topic name must match what the
        # publisher is using, or you won't receive any messages!
        #
        # TRY THIS: Run 'ros2 topic list' to see available topics
        # TRY THIS: Run 'ros2 topic info /chatter' to see subscribers
        # =====================================================================

        self.subscription_ = self.create_subscription(
            String,                     # Message type (must match publisher)
            self.TOPIC_NAME,            # Topic name (must match publisher)
            self.listener_callback,     # Function to call when message arrives
            self.QUEUE_SIZE             # Queue size
        )

        # Initialize message counter (used in exercises)
        self.message_count_ = 0

        # Note: We keep a reference to subscription_ to prevent garbage collection
        # In Python, if we didn't store this, it might get deleted!

        self.get_logger().info(
            f'HelloSubscriber started! Listening on {self.TOPIC_NAME}'
        )
        self.get_logger().info('Waiting for messages...')

    def listener_callback(self, msg):
        """
        Called automatically whenever a message arrives on /chatter.

        This is the heart of a subscriber node. When a publisher sends
        a message to our topic, ROS2 calls this function and passes
        the message as an argument.

        LEARNING POINT: Callback Processing
        ------------------------------------
        - Callbacks should be quick! Don't do heavy processing here.
        - For complex processing, consider storing data and processing elsewhere.
        - The message is already deserialized - just access msg.data directly.

        Args:
            msg: The received String message
                 Access the text with msg.data

        EXERCISE IDEAS:
        1. Add: self.message_count_ += 1
           Then print: f'Message #{self.message_count_}'

        2. Only print if self.message_count_ % 5 == 0

        3. Store self.last_time_ and calculate time difference
        """
        # Increment our message counter
        self.message_count_ += 1

        # Log the received message
        # The message content is in msg.data for String messages
        self.get_logger().info(
            f'Received [{self.message_count_}]: "{msg.data}"'
        )

        # =====================================================================
        # EXERCISE STARTER CODE (uncomment to try):
        # =====================================================================

        # Exercise 1: Print message count
        # self.get_logger().info(f'Total messages received: {self.message_count_}')

        # Exercise 2: Only print every 5th message
        # if self.message_count_ % 5 == 0:
        #     self.get_logger().info(f'5th message: {msg.data}')

        # Exercise 3: Calculate time between messages
        # (Requires adding self.last_time_ = None in __init__)
        # current_time = self.get_clock().now()
        # if self.last_time_ is not None:
        #     duration = (current_time - self.last_time_).nanoseconds / 1e9
        #     self.get_logger().info(f'Time since last: {duration:.3f} seconds')
        # self.last_time_ = current_time


def main(args=None):
    """
    Main entry point for the hello_subscriber node.

    LEARNING POINT: Why spin() is Essential
    ----------------------------------------
    Without spin(), your node would:
    1. Create the subscription
    2. Exit immediately
    3. Never receive any messages!

    spin() keeps the node alive and processes incoming messages.
    When a message arrives, spin() calls your callback function.

    Args:
        args: Command-line arguments (passed by ROS2 launch system)
    """
    rclpy.init(args=args)

    node = HelloSubscriber()

    try:
        # spin() blocks here, processing callbacks when messages arrive
        rclpy.spin(node)

    except KeyboardInterrupt:
        node.get_logger().info('Keyboard interrupt, shutting down...')

    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
