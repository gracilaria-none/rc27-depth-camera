"""只启动检测节点（相机已经在别处运行）。

所有检测参数（话题、颜色阈值、形状阈值……）都来自 ``detector_config``
指向的 JSON 文件，默认用包内的 ``config/detector_config.json``。
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description() -> LaunchDescription:
    share = get_package_share_directory('rgbd_shape_detector')
    default_config = os.path.join(share, 'config', 'detector_config.json')
    detector_config = LaunchConfiguration('detector_config')

    detector = Node(
        package='rgbd_shape_detector',
        executable='detector_node',
        name='rgbd_shape_detector',
        output='screen',
        parameters=[{'config_file': detector_config}],
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'detector_config', default_value=default_config,
            description='JSON 配置文件路径（话题、阈值等全部参数都在里面）'),
        detector,
    ])
