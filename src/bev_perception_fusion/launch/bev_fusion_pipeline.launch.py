from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    # Package share directory
    pkg_share = FindPackageShare('bev_perception_fusion')

    # Declare launch arguments
    mode_arg = DeclareLaunchArgument(
        'mode',
        default_value='balanced',
        description='Performance mode: accuracy, balanced, or speed'
    )

    config_dir_arg = DeclareLaunchArgument(
        'config_dir',
        default_value=PathJoinSubstitution([pkg_share, 'config', 'performance_mode']),
        description='Directory containing performance mode config files'
    )

    # Output converter node
    output_converter_node = Node(
        package='bev_perception_fusion',
        executable='output_converter_node.py',
        name='output_converter',
        output='screen',
        parameters=[{}]
    )

    # Performance mode manager node
    performance_mode_node = Node(
        package='bev_perception_fusion',
        executable='performance_mode_manager.py',
        name='performance_mode_manager',
        output='screen',
        parameters=[{
            'mode': LaunchConfiguration('mode'),
            'config_dir': LaunchConfiguration('config_dir')
        }]
    )

    return LaunchDescription([
        mode_arg,
        config_dir_arg,
        output_converter_node,
        performance_mode_node
    ])
