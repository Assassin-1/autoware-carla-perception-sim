from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    config_arg = DeclareLaunchArgument(
        'config',
        default_value='',
        description='Path to GUI configuration file'
    )

    gui_node = Node(
        package='bev_perception_gui',
        executable='run_gui.py',
        name='bev_perception_gui',
        output='screen',
        parameters=[{
            'config': LaunchConfiguration('config')
        }]
    )

    return LaunchDescription([
        config_arg,
        gui_node
    ])
