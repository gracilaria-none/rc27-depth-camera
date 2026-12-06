"""无实物演示：启动合成场景仿真 + 检测节点（还能顺带开 RViz2）。

    ros2 launch rgbd_shape_detector demo_sim.launch.py
    ros2 launch rgbd_shape_detector demo_sim.launch.py rviz:=true animate:=true

仿真发布 rgb8 彩色图、16UC1 毫米深度图、camera_info，话题在
``/scene_simulator/...`` 下；检测节点被指到这些话题上，其余流程与真机完全一致。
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
    # 演示用部分配置：深度优先 + 小方块尺寸（真机用 detector_config.json）
    default_config = os.path.join(share, 'config', 'detector_config_demo.json')

    scene_json = LaunchConfiguration('scene_json')
    detector_config = LaunchConfiguration('detector_config')

    simulator = Node(
        package='rgbd_shape_detector',
        executable='scene_simulator',
        name='scene_simulator',
        output='screen',
        parameters=[{
            # 用 ParameterValue(..., value_type=str) 包一层，
            # 否则 launch 会把 JSON 字符串当 YAML 解析成 dict
            'scene_json': ParameterValue(scene_json, value_type=str),
            'fps': ParameterValue(LaunchConfiguration('fps'), value_type=float),
            'animate': LaunchConfiguration('animate'),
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
            'detector_config', default_value=default_config,
            description='检测参数 JSON 文件'),
        DeclareLaunchArgument(
            'scene_json', default_value='',
            description='场景 JSON（留空用默认：红正方体/蓝球/红蓝双色正方体/红球）'),
        DeclareLaunchArgument('fps', default_value='10.0',
                              description='仿真帧率'),
        DeclareLaunchArgument('animate', default_value='false',
                              description='物体是否左右缓慢移动'),
        DeclareLaunchArgument('noise_std_mm', default_value='2.0',
                              description='深度噪声标准差（毫米）'),
        DeclareLaunchArgument('rviz', default_value='false',
                              description='是否打开 RViz2'),
        DeclareLaunchArgument(
            'dashboard', default_value='true',
            description='是否打开可视化界面（还受 JSON 的 enable_dashboard 控制）'),

        simulator,
        detector,
        dashboard,
        rviz,
    ])
