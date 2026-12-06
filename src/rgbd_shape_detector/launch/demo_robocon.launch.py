"""ROBOCON 2026 场景的无相机仿真：深度优先 + 350/350/200mm 方块。

    ros2 launch rgbd_shape_detector demo_robocon.launch.py
    ros2 launch rgbd_shape_detector demo_robocon.launch.py rviz:=true

不需要深度相机：仿真节点按 config/robocon_scene.json 渲染 RGB + 深度，
检测节点用 config/detector_config.json（深度优先 + ROBOCON 尺寸），
流程与真机完全一致。
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

SIM_NS = '/scene_simulator'


def generate_launch_description() -> LaunchDescription:
    share = get_package_share_directory('rgbd_shape_detector')
    detector_config = LaunchConfiguration('detector_config')
    scene_json = LaunchConfiguration('scene_json')

    simulator = Node(
        package='rgbd_shape_detector',
        executable='scene_simulator',
        name='scene_simulator',
        output='screen',
        parameters=[{
            'scene_json': ParameterValue(scene_json, value_type=str),
            'fps': ParameterValue(LaunchConfiguration('fps'), value_type=float),
            'noise_std_mm': ParameterValue(LaunchConfiguration('noise_std_mm'), value_type=float),
        }],
    )

    detector = Node(
        package='rgbd_shape_detector',
        executable='detector_node',
        name='rgbd_shape_detector',
        output='screen',
        parameters=[
            {
                'config_file': detector_config,
                # 仿真话题和真机不同，这里显式覆盖；其余参数仍然来自 JSON
                'color_topic': SIM_NS + '/color/image_raw',
                'depth_topic': SIM_NS + '/aligned_depth_to_color/image_raw',
                'camera_info_topic': SIM_NS + '/color/camera_info',
            },
        ],
    )

    dashboard = Node(
        package='rgbd_shape_detector',
        executable='dashboard',
        name='rgbd_dashboard',
        output='screen',
        parameters=[{
            'config_file': detector_config,
            'depth_topic': SIM_NS + '/aligned_depth_to_color/image_raw',
        }],
        condition=IfCondition(LaunchConfiguration('dashboard')),
    )

    rviz = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        output='screen',
        arguments=['-d', os.path.join(share, 'rviz', 'detector.rviz')],
        condition=IfCondition(LaunchConfiguration('rviz')),
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'detector_config',
            default_value=os.path.join(share, 'config', 'detector_config.json'),
            description='检测参数 JSON（默认就是 ROBOCON 部署配置）'),
        DeclareLaunchArgument(
            'scene_json',
            default_value=os.path.join(share, 'config', 'robocon_scene.json'),
            description='仿真场景 JSON（文件路径或 JSON 字符串）'),
        DeclareLaunchArgument('fps', default_value='10.0'),
        DeclareLaunchArgument('noise_std_mm', default_value='2.0'),
        DeclareLaunchArgument('rviz', default_value='false'),
        DeclareLaunchArgument(
            'dashboard', default_value='true',
            description='是否打开可视化界面（还受 JSON 的 enable_dashboard 控制）'),

        simulator,
        detector,
        dashboard,
        rviz,
    ])
