"""Start the detector on external, simulated, or RealSense inputs."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, GroupAction, IncludeLaunchDescription,
                            OpaqueFunction, SetEnvironmentVariable)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from rgbd_cube_and_tower_arm.config import load

PKG = 'rgbd_cube_and_tower_arm'


def _image_environment(context):
    profiles = ('FASTRTPS_DEFAULT_PROFILES_FILE', 'FASTDDS_DEFAULT_PROFILES_FILE')
    defaults = ('DEFAULT_FASTRTPS_PROFILES.xml', 'DEFAULT_FASTDDS_PROFILES.xml')
    if (any(key in context.environment for key in profiles)
            or any(os.path.isfile(name) for name in defaults)
            or context.environment.get('SKIP_DEFAULT_XML') == '1'
            or context.environment.get('RMW_IMPLEMENTATION', 'rmw_fastrtps_cpp') != 'rmw_fastrtps_cpp'):
        return {}
    path = os.path.join(get_package_share_directory(PKG), 'config', 'arm_images.xml')
    return {'FASTRTPS_DEFAULT_PROFILES_FILE': path}


def _nodes(context):
    source = LaunchConfiguration('source').perform(context)
    path = LaunchConfiguration('config').perform(context)
    cfg = load(path)
    image_env = _image_environment(context)
    nodes = []
    remaps = []
    if source == 'realsense':
        # Resolve the driver only when actually starting it.
        driver = os.path.join(get_package_share_directory('realsense2_camera'), 'launch', 'rs_launch.py')
        nodes.append(GroupAction(scoped=True, forwarding=False, actions=[
            *[SetEnvironmentVariable(key, value) for key, value in image_env.items()],
            IncludeLaunchDescription(PythonLaunchDescriptionSource(driver), launch_arguments={
                'enable_sync': 'true', 'align_depth.enable': 'true', 'pointcloud.enable': 'false',
                'rgb_camera.color_profile': LaunchConfiguration('color_profile').perform(context),
                'depth_module.depth_profile': LaunchConfiguration('depth_profile').perform(context),
            }.items())]))
    if source == 'synthetic':
        remaps = [(cfg[key], f'/{PKG}/sim/{key}')
                  for key in ('color_topic', 'depth_topic', 'camera_info_topic')]
        nodes.append(Node(package=PKG, executable='synthetic_camera', remappings=remaps,
                          additional_env=image_env, output='screen', parameters=[{'config_file': path}]))
    params = {
        'config_file': path,
        'reliable_input': source == 'synthetic' or cfg['reliable_input'],
        'use_sim_time': IfCondition(LaunchConfiguration('use_sim_time')).evaluate(context),
    }
    detector_params = dict(params, arm_config=LaunchConfiguration('arm_config'),
                           synthetic_pose=source == 'synthetic')
    nodes.append(Node(package=PKG, executable='cube_and_tower', remappings=remaps,
                      additional_env=image_env, output='screen', parameters=[detector_params]))
    nodes.append(Node(package=PKG, executable='arm_state', output='screen',
                      condition=IfCondition(LaunchConfiguration('arm')),
                      parameters=[{'arm_config': LaunchConfiguration('arm_config'),
                                   'use_sim_time': params['use_sim_time']}]))
    if cfg['enable_dashboard']:
        nodes.append(Node(package=PKG, executable='dashboard', remappings=remaps,
                          condition=IfCondition(LaunchConfiguration('dashboard')),
                          output='screen', parameters=[params]))
    return nodes


def generate_launch_description():
    default = os.path.join(get_package_share_directory(PKG), 'config', 'cube_and_tower.json')
    return LaunchDescription([
        DeclareLaunchArgument('source', default_value='external',
                              choices=['external', 'realsense', 'synthetic'],
                              description='已启动的相机/rosbag、启动 D435 驱动，或运行合成相机'),
        DeclareLaunchArgument('config', default_value=default),
        DeclareLaunchArgument('arm', default_value='true', description='读取四轴机械臂关节角'),
        DeclareLaunchArgument('arm_config', default_value=os.path.join(
            get_package_share_directory(PKG), 'config', 'arm.json')),
        DeclareLaunchArgument('color_profile', default_value='640x480x30'),
        DeclareLaunchArgument('depth_profile', default_value='848x480x30'),
        DeclareLaunchArgument('dashboard', default_value='true',
                              description='启动独立 ARM 监控窗口（需 enable_dashboard=true）'),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        OpaqueFunction(function=_nodes),
    ])
