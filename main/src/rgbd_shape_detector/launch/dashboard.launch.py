"""打开检测监控窗口。

    ros2 launch rgbd_shape_detector dashboard.launch.py
    ros2 launch rgbd_shape_detector dashboard.launch.py demo:=true   # 无相机：同时起 ROBOCON 仿真

窗口是只读的：订阅 ``annotated_image`` / ``depth_topic`` / ``detections`` /
``object_matrix``，不发布任何话题，也不修改检测参数。
``demo:=true`` 时由 demo_robocon.launch.py 自己带界面（使用仿真话题），这里不再重复启动。
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition, UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description() -> LaunchDescription:
    share = get_package_share_directory('rgbd_shape_detector')
    demo = LaunchConfiguration('demo')

    simulator = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(share, 'launch', 'demo_robocon.launch.py')),
        condition=IfCondition(demo),
    )

    viewer = Node(
        package='rgbd_shape_detector',
        executable='dashboard',
        name='rgbd_dashboard',
        output='screen',
        parameters=[{
            'config_file': LaunchConfiguration('config_file'),
            'depth_topic': LaunchConfiguration('depth_topic'),
            'annotated_topic': LaunchConfiguration('annotated_topic'),
            'detections_topic': LaunchConfiguration('detections_topic'),
            'matrix_topic': LaunchConfiguration('matrix_topic'),
            'angle_unit': LaunchConfiguration('angle_unit'),
        }],
        condition=UnlessCondition(demo),
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'config_file',
            default_value=os.path.join(share, 'config', 'detector_config.json'),
            description='检测参数 JSON（界面读取其中的 enable_dashboard）'),
        DeclareLaunchArgument(
            'demo', default_value='false',
            description='同时启动 ROBOCON 仿真 + 检测（不需要相机）'),
        DeclareLaunchArgument(
            'depth_topic', default_value='',
            description='深度图话题；留空 = 用 JSON 里的 depth_topic'),
        DeclareLaunchArgument(
            'annotated_topic',
            default_value='/rgbd_shape_detector/annotated_image',
            description='标注图话题'),
        DeclareLaunchArgument(
            'detections_topic',
            default_value='/rgbd_shape_detector/detections',
            description='JSON 检测结果话题'),
        DeclareLaunchArgument(
            'matrix_topic',
            default_value='/rgbd_shape_detector/object_matrix',
            description='N×3 物体矩阵话题'),
        DeclareLaunchArgument(
            'angle_unit', default_value='',
            description='矩阵角度单位标注（rad/deg）；留空 = 跟随 JSON 的 angle_in_degrees'),
        simulator,
        viewer,
    ])
