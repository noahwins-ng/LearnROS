# =============================================================================
# Utilities Package
# =============================================================================
# This package contains shared utility functions and classes used across
# all modules in the ros2_learning_bot package.
#
# Contents:
# - helpers.py:     General utility functions (math, conversions, etc.)
# - robot_state.py: Class for tracking robot state (position, velocity, etc.)
# =============================================================================

from .helpers import (
    quaternion_to_euler,
    euler_to_quaternion,
    normalize_angle,
    clamp,
    distance_2d,
    angle_to_target,
)

from .robot_state import RobotState

__all__ = [
    'quaternion_to_euler',
    'euler_to_quaternion',
    'normalize_angle',
    'clamp',
    'distance_2d',
    'angle_to_target',
    'RobotState',
]
