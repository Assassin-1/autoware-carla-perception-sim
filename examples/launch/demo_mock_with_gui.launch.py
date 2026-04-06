from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

import os


def generate_launch_description():
    # Launch arguments
    mode_arg = DeclareLaunchArgument(
        'mode',
        default_value='balanced',
        description='Performance mode: accuracy, balanced, or speed'
    )

    rate_arg = DeclareLaunchArgument(
        'rate',
        default_value='5.0',
        description='Publish rate in Hz'
    )

    topic_arg = DeclareLaunchArgument(
        'topic',
        default_value='/perception/bev_objects',
        description='BEV objects topic name'
    )

    # Mock data publisher (using Python script)
    # Note: This expects to be run from the examples directory
    # or the working directory must be set to the examples directory
    mock_publisher = ExecuteProcess(
        cmd=['python3', 'demo_ros_publisher.py',
             '--mode', LaunchConfiguration('mode'),
             '--rate', LaunchConfiguration('rate'),
             '--topic', LaunchConfiguration('topic')],
        output='screen',
        name='mock_publisher'
    )

    return LaunchDescription([
        mode_arg,
        rate_arg,
        topic_arg,
        mock_publisher
    ])
