"""只识别三类规定立方体：D435 + rgbd_cube_and_tower 节点 + 可选监控界面。

    ros2 launch rgbd_cube_and_tower cube_and_tower.launch.py
    ros2 launch rgbd_cube_and_tower cube_and_tower.launch.py dashboard:=false
    ros2 launch rgbd_cube_and_tower cube_and_tower.launch.py camera:=false
    ros2 launch rgbd_cube_and_tower cube_and_tower.launch.py config:=/path/to/my.json

相机用厂商的 ``rs_launch.py``（稳定），但用 GroupAction 隔离父 launch 的配置，
避免它打印 "Parameter 'xxx' is not supported" 警告。

Ubuntu 22.04 / ROS 2 Humble 版：相机驱动是可选的。没装
``ros-humble-realsense2-camera``（或本机没接 D435）时，这里不再抛
``PackageNotFoundError``，只打印一条提示并跳过相机节点，检测节点照常启动，
等外部话题喂 RGB-D（bag、另一台机器、自己的驱动）。
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, GroupAction,
                            IncludeLaunchDescription, LogInfo)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

CAMERA_DRIVER = 'realsense2_camera'


def _realsense_launch_file() -> str:
    """返回 ``rs_launch.py`` 的绝对路径；驱动没装时返回空字符串。"""
    try:
        share = get_package_share_directory(CAMERA_DRIVER)
    except Exception:  # noqa: BLE001 - PackageNotFoundError 等
        return ''
    path = os.path.join(share, 'launch', 'rs_launch.py')
    return path if os.path.isfile(path) else ''


def generate_launch_description() -> LaunchDescription:
    share = get_package_share_directory('rgbd_cube_and_tower')
    default_config = os.path.join(share, 'config', 'cube_and_tower.json')
    config = LaunchConfiguration('config')
    camera_launch = _realsense_launch_file()

    actions = [
        DeclareLaunchArgument(
            'config', default_value=default_config,
            description='严格配置 JSON（三种边长、话题、界面开关）'),
        DeclareLaunchArgument(
            'camera', default_value='true',
            description='是否随本 launch 启动 D435 驱动；驱动未安装时自动跳过'),
        DeclareLaunchArgument(
            'color_profile', default_value='640x480x30',
            description='彩色流 宽x高x帧率'),
        DeclareLaunchArgument(
            'depth_profile', default_value='848x480x30',
            description='深度流 宽x高x帧率'),
        DeclareLaunchArgument(
            'dashboard', default_value='true',
            description='是否打开监控界面（还受 JSON 的 enable_dashboard 控制）'),
    ]

    if not camera_launch:
        actions.append(LogInfo(msg=(
            f'[rgbd_cube_and_tower] 未找到相机驱动包 {CAMERA_DRIVER}，'
            '跳过相机节点；检测节点照常启动，等待外部 RGB-D 话题。'
            '接了 D435 请先 sudo apt install ros-humble-realsense2-camera。')))
    else:
        actions.append(
            GroupAction(
                actions=[
                    IncludeLaunchDescription(
                        PythonLaunchDescriptionSource(camera_launch),
                        launch_arguments={
                            'align_depth.enable': 'true',
                            'enable_sync': 'true',
                            'pointcloud.enable': 'false',
                            'rgb_camera.color_profile':
                                LaunchConfiguration('color_profile'),
                            'depth_module.depth_profile':
                                LaunchConfiguration('depth_profile'),
                        }.items(),
                    ),
                ],
                scoped=True,
                forwarding=False,
                launch_configurations={
                    'rgb_camera.color_profile': LaunchConfiguration('color_profile'),
                    'depth_module.depth_profile': LaunchConfiguration('depth_profile'),
                },
                condition=IfCondition(LaunchConfiguration('camera')),
            ))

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

    return LaunchDescription(actions + [detector, dashboard])
