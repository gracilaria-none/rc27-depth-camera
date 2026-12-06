"""只识别三类规定立方体：D435 + rgbd_single_cube_only 节点 + 可选监控界面。

    ros2 launch rgbd_single_cube_only cube_only.launch.py
    ros2 launch rgbd_single_cube_only cube_only.launch.py dashboard:=false
    ros2 launch rgbd_single_cube_only cube_only.launch.py config:=/path/to/my.json

相机用厂商的 ``rs_launch.py``（稳定），但用 GroupAction 隔离父 launch 的配置，
避免它打印 "Parameter 'xxx' is not supported" 警告。
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, GroupAction,
                            IncludeLaunchDescription)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description() -> LaunchDescription:
    share = get_package_share_directory('rgbd_single_cube_only')
    camera_share = get_package_share_directory('realsense2_camera')
    default_config = os.path.join(share, 'config', 'cube_only.json')
    config = LaunchConfiguration('config')

    camera = GroupAction(
        actions=[
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    os.path.join(camera_share, 'launch', 'rs_launch.py')),
                launch_arguments={
                    'align_depth.enable': 'true',
                    'enable_sync': 'true',
                    'pointcloud.enable': 'false',
                    'rgb_camera.color_profile':
                        LaunchConfiguration('rgb_camera.color_profile'),
                    'depth_module.depth_profile':
                        LaunchConfiguration('depth_module.depth_profile'),
                }.items(),
            ),
        ],
        scoped=True,
        forwarding=False,
        launch_configurations={
            'rgb_camera.color_profile': LaunchConfiguration('color_profile'),
            'depth_module.depth_profile': LaunchConfiguration('depth_profile'),
        },
    )

    detector = Node(
        package='rgbd_single_cube_only',
        executable='cube_only',
        name='rgbd_cube_only',
        output='screen',
        parameters=[{'config_file': config}],
    )

    # 复用 rgbd_shape_detector 的只读监控界面，话题指向本节点
    dashboard = Node(
        package='rgbd_shape_detector',
        executable='dashboard',
        name='rgbd_dashboard',
        output='screen',
        parameters=[{
            'config_file': config,
            'annotated_topic': '/rgbd_cube_only/annotated_image',
            'depth_topic': '/camera/camera/aligned_depth_to_color/image_raw',
            'detections_topic': '/rgbd_cube_only/detections',
            'matrix_topic': '/rgbd_cube_only/object_matrix',
        }],
        condition=IfCondition(LaunchConfiguration('dashboard')),
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'config', default_value=default_config,
            description='严格配置 JSON（三种边长、话题、界面开关）'),
        DeclareLaunchArgument(
            'color_profile', default_value='640x480x30',
            description='彩色流 <宽>x<高>x<帧率>'),
        DeclareLaunchArgument(
            'depth_profile', default_value='848x480x30',
            description='深度流 <宽>x<高>x<帧率>'),
        DeclareLaunchArgument(
            'dashboard', default_value='true',
            description='是否打开监控界面（还受 JSON 的 enable_dashboard 控制）'),
        camera,
        detector,
        dashboard,
    ])
