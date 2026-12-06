"""启动 RealSense D435 相机 + 检测节点（一条龙）。

默认已经打开 ``align_depth.enable:=true``，因为检测节点需要
``aligned_depth_to_color`` 这种「和彩色图逐像素对齐」的深度图。
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, GroupAction,
                            IncludeLaunchDescription)
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node


def generate_launch_description() -> LaunchDescription:
    detector_share = get_package_share_directory('rgbd_shape_detector')
    camera_share = get_package_share_directory('realsense2_camera')
    default_config = os.path.join(detector_share, 'config', 'detector_config.json')

    use_rviz = LaunchConfiguration('rviz')
    detector_config = LaunchConfiguration('detector_config')

    # 用厂商的 rs_launch.py（稳定），但把参数名映射成它支持的键并用
    # GroupAction(forwarding=False) 隔离父 launch 的配置，避免它打印
    # "Parameter 'xxx' is not supported" 警告。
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
            # 在进入子作用域前求值，再以 rs_launch 支持的名字塞进去
            'rgb_camera.color_profile': LaunchConfiguration('color_profile'),
            'depth_module.depth_profile': LaunchConfiguration('depth_profile'),
        },
    )

    # 话题等全部参数都来自 detector_config 指向的 JSON，这里只传配置文件路径，
    # 避免 launch 的默认值把 JSON 里的设置盖掉
    detector = Node(
        package='rgbd_shape_detector',
        executable='detector_node',
        name='rgbd_shape_detector',
        output='screen',
        parameters=[{'config_file': detector_config}],
    )

    dashboard = Node(
        package='rgbd_shape_detector',
        executable='dashboard',
        name='rgbd_dashboard',
        output='screen',
        parameters=[{'config_file': detector_config}],
        condition=IfCondition(LaunchConfiguration('dashboard')),
    )

    rviz_config = os.path.join(detector_share, 'rviz', 'detector.rviz')
    rviz = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        output='screen',
        arguments=['-d', rviz_config],
        condition=IfCondition(use_rviz),
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'detector_config', default_value=default_config,
            description='检测参数 JSON 文件（话题、阈值等全部参数）'),
        DeclareLaunchArgument(
            'color_profile', default_value='640x480x30',
            description='彩色流 <宽>x<高>x<帧率>'),
        DeclareLaunchArgument(
            'depth_profile', default_value='848x480x30',
            description='深度流 <宽>x<高>x<帧率>'),
        DeclareLaunchArgument('rviz', default_value='false',
                              description='是否同时打开 RViz2'),
        DeclareLaunchArgument(
            'dashboard', default_value='true',
            description='是否打开可视化界面（还受 JSON 的 enable_dashboard 控制）'),

        camera,
        detector,
        dashboard,
        rviz,
    ])
