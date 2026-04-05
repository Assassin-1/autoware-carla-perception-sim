"""
BEV Perception GUI - Shared Core Library
"""

from .config_manager import BevPerceptionConfig
from .data_processor import BevDataProcessor
from . import constants

__all__ = [
    'BevPerceptionConfig',
    'BevDataProcessor',
    'constants'
]

# ROS 2 interface is optional
try:
    from .ros2_interface import BevPerceptionRosInterface
    __all__.append('BevPerceptionRosInterface')
except ImportError:
    pass
