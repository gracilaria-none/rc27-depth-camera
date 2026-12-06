"""只识别三类规定立方体：D435 + rgbd_cube_and_tower 节点 + 可选监控界面。

    ros2 launch rgbd_cube_and_tower cube_and_tower.launch.py
    ros2 launch rgbd_cube_and_tower cube_and_tower.launch.py dashboard:=false
    ros2 launch rgbd_cube_and_tower cube_and_tower.launch.py config:=/path/to/my.json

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
    share = get_package_share_directory('rgbd_cube_and_tower')
    camera_share = get_package_share_directory('realsense2_camera')
    default_config = os.path.join(share, 'config', 'cube_and_tower.json')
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
        package='rgbd_cube_and_tower',
        executable='cube_and_tower',
        name='rgbd_cube_and_tower',
        output='screen',
        parameters=[{'config_file': config}],
    )

    # 本包自带的只读监控界面，话题指向本节点
    dashboard = Node(
        package='rgbd_cube_and_tower',
        executable='dashboard',
        name='rgbd_dashboard',
        output='screen',
        parameters=[{
            'config_file': config,
            'annotated_topic': '/rgbd_cube_and_tower/annotated_image',
            'depth_topic': '/camera/camera/aligned_depth_to_color/image_raw',
            'detections_topic': '/rgbd_cube_and_tower/detections',
            'matrix_topic': '/rgbd_cube_and_tower/object_matrix',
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
