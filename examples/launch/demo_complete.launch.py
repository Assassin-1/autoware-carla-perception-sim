from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, ThisLaunchFileDir
from launch_ros.actions import Node


def generate_launch_description():
    # Launch arguments
    mode_arg = DeclareLaunchArgument(
        'mode',
        default_value='balanced',
        description='Performance mode: accuracy, balanced, or speed'
    )

    use_carla_arg = DeclareLaunchArgument(
        'use_carla',
        default_value='false',
        description='Whether to use CARLA simulator'
    )

    # Include mock demo
    mock_demo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            ThisLaunchFileDir(), '/demo_mock_with_gui.launch.py'
        ]),
        launch_arguments={
            'mode': LaunchConfiguration('mode')
        }.items()
    )

    # GUI node (PyQt)
    gui_node = Node(
        package='bev_perception_gui',
        executable='run_gui.py',
        name='bev_perception_gui',
        output='screen'
    )

    return LaunchDescription([
        mode_arg,
        use_carla_arg,
        mock_demo,
        gui_node
    ])
