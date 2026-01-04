#!/usr/bin/env python3
"""
Hello Publisher - Your First ROS2 Publisher Node
=================================================

This is the simplest possible ROS2 publisher. It publishes "Hello ROS2!"
messages to a topic called /chatter at 1 Hz (once per second).

LEARNING OBJECTIVES:
- Understand how to create a ROS2 node
- Learn how to create a publisher
- Understand timer-based callbacks
- See the basic structure of a ROS2 Python node

RUN THIS NODE:
    ros2 run ros2_learning_bot hello_publisher

SEE THE MESSAGES:
    ros2 topic echo /chatter

EXERCISE:
    1. Change the message content to include your name
    2. Change the publishing rate to 2 Hz (twice per second)
    3. Add the current time to each message
"""

# =============================================================================
# IMPORTS
# =============================================================================
# rclpy is the ROS2 Python client library - you'll import this in every node
import rclpy
from rclpy.node import Node

# std_msgs contains standard message types
# String is a simple message type containing just text
from std_msgs.msg import String


# =============================================================================
# NODE CLASS
# =============================================================================
# In ROS2, we typically create nodes as classes that inherit from Node
# This gives us access to all the ROS2 functionality we need

class HelloPublisher(Node):
    """
    A simple publisher node that sends "Hello ROS2!" messages.

    This node demonstrates:
    - Node initialization and naming
    - Creating a publisher for a specific topic and message type
    - Using a timer to call a function periodically
    - Publishing messages to a topic

    Attributes:
        publisher_: The publisher object that sends messages
        timer_:     Timer that triggers our publishing callback
        count_:     Counter to track how many messages we've sent
    """

    # -------------------------------------------------------------------------
    # Node Configuration Constants
    # -------------------------------------------------------------------------
    # Using named constants makes code easier to understand and modify
    # EXERCISE: Try changing these values!

    TOPIC_NAME = '/chatter'           # The topic we publish to
    PUBLISH_RATE_HZ = 1.0             # How often to publish (Hz = times per second)
    QUEUE_SIZE = 10                   # How many messages to buffer if subscriber is slow

    def __init__(self):
        """
        Initialize the HelloPublisher node.

        This is called once when the node starts. Here we:
        1. Initialize the parent Node class with our node name
        2. Create a publisher for String messages on /chatter
        3. Create a timer that calls our callback function periodically
        4. Initialize any variables we need

        LEARNING POINT: Node Names
        --------------------------
        The string 'hello_publisher' is the node name. This appears in:
        - ros2 node list
        - rqt_graph
        - Log messages

        Node names should be:
        - Descriptive of what the node does
        - Lowercase with underscores
        - Unique (no two nodes should have the same name)
        """
        # Call the parent class constructor with our node name
        # super().__init__() is standard Python for calling parent class methods
        super().__init__('hello_publisher')

        # =====================================================================
        # LEARNING POINT: Creating a Publisher
        # =====================================================================
        # create_publisher() takes three arguments:
        # 1. Message type (String) - What kind of messages we'll send
        # 2. Topic name ('/chatter') - Where we'll send them
        # 3. Queue size (10) - How many messages to buffer
        #
        # The queue (QoS) helps handle situations where messages are produced
        # faster than they can be consumed. A queue size of 10 is common.
        #
        # TRY THIS: Run 'ros2 topic info /chatter' to see publisher info
        # =====================================================================

        self.publisher_ = self.create_publisher(
            String,                  # Message type
            self.TOPIC_NAME,         # Topic name
            self.QUEUE_SIZE          # Queue size (QoS)
        )

        # =====================================================================
        # LEARNING POINT: Creating a Timer
        # =====================================================================
        # create_timer() takes two arguments:
        # 1. Period in seconds (1.0 = once per second = 1 Hz)
        # 2. Callback function to call when timer fires
        #
        # The timer runs in the background and calls our callback function
        # at the specified rate. This is how we publish periodically.
        #
        # NOTE: 1/PUBLISH_RATE_HZ converts Hz to seconds
        #       1 Hz = 1.0 second period
        #       2 Hz = 0.5 second period
        # =====================================================================

        timer_period_seconds = 1.0 / self.PUBLISH_RATE_HZ
        self.timer_ = self.create_timer(timer_period_seconds, self.timer_callback)

        # Initialize our message counter
        # This is just for demonstration - we include it in our message
        self.count_ = 0

        # Log that we've started up successfully
        # get_logger().info() prints an informational message
        self.get_logger().info(
            f'HelloPublisher started! Publishing to {self.TOPIC_NAME} '
            f'at {self.PUBLISH_RATE_HZ} Hz'
        )

    def timer_callback(self):
        """
        Called every time the timer fires (once per second by default).

        This function:
        1. Creates a new String message
        2. Sets the message content
        3. Publishes the message
        4. Logs what we sent

        LEARNING POINT: Callback Functions
        -----------------------------------
        In ROS2, much of the work happens in "callback" functions.
        These are functions that get called automatically when:
        - A timer fires (like here)
        - A message is received (subscribers)
        - A service request comes in

        You don't call these functions directly - ROS2 calls them for you!
        """
        # Create a new String message
        # String() creates an empty message object
        msg = String()

        # Set the message data
        # String messages have a single field called 'data'
        msg.data = f'Hello ROS2! Message #{self.count_}'

        # Increment our counter for next time
        self.count_ += 1

        # Publish the message
        # This sends the message to all subscribers on the topic
        self.publisher_.publish(msg)

        # Log what we published (helpful for debugging)
        # In production code, you might use DEBUG level instead
        self.get_logger().info(f'Published: "{msg.data}"')


# =============================================================================
# MAIN FUNCTION
# =============================================================================

def main(args=None):
    """
    Main entry point for the hello_publisher node.

    This function:
    1. Initializes the ROS2 Python client library
    2. Creates our HelloPublisher node
    3. Keeps the node running until interrupted (Ctrl+C)
    4. Cleans up when done

    LEARNING POINT: ROS2 Node Lifecycle
    ------------------------------------
    Every ROS2 Python node follows this pattern:
    1. rclpy.init()           - Initialize ROS2
    2. Create node instance   - Set up your node
    3. rclpy.spin()           - Keep running and processing callbacks
    4. node.destroy_node()    - Clean up the node
    5. rclpy.shutdown()       - Shut down ROS2

    The spin() function is important - it keeps your node alive and
    processes callbacks. Without it, your node would exit immediately!

    Args:
        args: Command-line arguments (passed by ROS2 launch system)
    """
    # Initialize the ROS2 Python client library
    # This must be called before creating any nodes
    rclpy.init(args=args)

    # Create an instance of our node
    node = HelloPublisher()

    try:
        # Keep the node running and processing callbacks
        # spin() blocks until the node is shut down (e.g., Ctrl+C)
        rclpy.spin(node)

    except KeyboardInterrupt:
        # Handle Ctrl+C gracefully
        # This is optional but makes the output cleaner
        node.get_logger().info('Keyboard interrupt, shutting down...')

    finally:
        # Clean up: destroy the node and shut down ROS2
        # This is good practice even though Python would clean up anyway
        node.destroy_node()
        rclpy.shutdown()


# =============================================================================
# SCRIPT ENTRY POINT
# =============================================================================
# This is standard Python: if this file is run directly (not imported),
# call the main() function

if __name__ == '__main__':
    main()
