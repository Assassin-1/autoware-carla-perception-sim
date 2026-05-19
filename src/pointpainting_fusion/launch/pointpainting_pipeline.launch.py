from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    # Package share directory
    pkg_share = FindPackageShare('pointpainting_fusion')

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

    # Semantic segmentation camera node
    enable_seg_arg = DeclareLaunchArgument(
        'enable_semantic_seg',
        default_value='true',
        description='Enable CARLA semantic segmentation camera'
    )
    seg_host_arg = DeclareLaunchArgument(
        'carla_host',
        default_value='127.0.0.1',
        description='CARLA host IP'
    )

    # Output converter node
    output_converter_node = Node(
        package='pointpainting_fusion',
        executable='output_converter_node.py',
        name='output_converter',
        output='screen',
        parameters=[{}]
    )

    # Performance mode manager node
    performance_mode_node = Node(
        package='pointpainting_fusion',
        executable='performance_mode_manager.py',
        name='performance_mode_manager',
        output='screen',
        parameters=[{
            'mode': LaunchConfiguration('mode'),
            'config_dir': LaunchConfiguration('config_dir')
        }]
    )

    # Semantic segmentation camera node（崩溃后自动重启，最多3次）
    semantic_seg_node = Node(
        package='pointpainting_fusion',
        executable='semantic_segmentation_node.py',
        name='semantic_segmentation',
        output='screen',
        respawn=True,
        respawn_delay=5.0,
        parameters=[{
            'host': LaunchConfiguration('carla_host'),
            'fps': 10.0,
            'width': 1920,
            'height': 1080,
            'fov': 90.0
        }]
    )

    # Detection overlay node (3D框投影到图像)
    detection_overlay_node = Node(
        package='pointpainting_fusion',
        executable='detection_overlay_node.py',
        name='detection_overlay',
        output='screen',
        respawn=True,
        respawn_delay=3.0,
        parameters=[{
            'camera_topic': '/sensing/camera/CAM_FRONT/image_raw',
            'detection_topic': '/perception/object_recognition/detection/objects'
        }]
    )

    # PointPainting core fusion node (LiDAR + semantic → painted pointcloud)
    point_painting_fusion_node = Node(
        package='pointpainting_fusion',
        executable='point_painting_fusion_node.py',
        name='point_painting_fusion',
        output='screen',
        respawn=True,
        respawn_delay=3.0,
        parameters=[{}]
    )

    # Semantic consistency checker (adjust detection confidence)
    semantic_consistency_node = Node(
        package='pointpainting_fusion',
        executable='semantic_consistency_checker_node.py',
        name='semantic_consistency_checker',
        output='screen',
        respawn=True,
        respawn_delay=3.0,
        parameters=[{}]
    )

    return LaunchDescription([
        mode_arg,
        config_dir_arg,
        enable_seg_arg,
        seg_host_arg,
        output_converter_node,
        performance_mode_node,
        semantic_seg_node,
        detection_overlay_node,
        point_painting_fusion_node,
        semantic_consistency_node
    ])
