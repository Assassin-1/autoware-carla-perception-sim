from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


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
    mock_publisher = ExecuteProcess(
        cmd=['python3', 'demo_ros_publisher.py',
             '--mode', LaunchConfiguration('mode'),
             '--rate', LaunchConfiguration('rate'),
             '--topic', LaunchConfiguration('topic')],
        cwd='/home/ryan/autoware-carla-perception-sim/examples',
        output='screen',
        name='mock_publisher'
    )

    # Performance mode manager
    performance_mode_node = Node(
        package='bev_perception_fusion',
        executable='performance_mode_manager.py',
        name='performance_mode_manager',
        output='screen',
        parameters=[{
            'mode': LaunchConfiguration('mode')
        }]
    )

    # Output converter
    output_converter_node = Node(
        package='bev_perception_fusion',
        executable='output_converter_node.py',
        name='output_converter',
        output='screen'
    )

    return LaunchDescription([
        mode_arg,
        rate_arg,
        topic_arg,
        mock_publisher,
        performance_mode_node,
        output_converter_node
    ])
