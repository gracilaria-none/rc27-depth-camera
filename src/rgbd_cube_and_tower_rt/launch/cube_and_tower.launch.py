"""Start the detector on external, simulated, or RealSense inputs."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, GroupAction, IncludeLaunchDescription,
                            OpaqueFunction)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from rgbd_cube_and_tower_rt.config import load

PKG = 'rgbd_cube_and_tower_rt'


def _nodes(context):
    source = LaunchConfiguration('source').perform(context)
    path = LaunchConfiguration('config').perform(context)
    cfg = load(path)
    nodes = []
    remaps = []
    if source == 'realsense':
        # Resolve the driver only when actually starting it.
        driver = os.path.join(get_package_share_directory('realsense2_camera'), 'launch', 'rs_launch.py')
        nodes.append(GroupAction(scoped=True, forwarding=False, actions=[
            IncludeLaunchDescription(PythonLaunchDescriptionSource(driver), launch_arguments={
                'enable_sync': 'true', 'align_depth.enable': 'true', 'pointcloud.enable': 'false',
                'rgb_camera.color_profile': LaunchConfiguration('color_profile').perform(context),
                'depth_module.depth_profile': LaunchConfiguration('depth_profile').perform(context),
            }.items())]))
    if source == 'synthetic':
        remaps = [(cfg[key], f'/{PKG}/sim/{key}')
                  for key in ('color_topic', 'depth_topic', 'camera_info_topic')]
        nodes.append(Node(package=PKG, executable='synthetic_camera', remappings=remaps,
                          output='screen', parameters=[{'config_file': path}]))
    params = {
        'config_file': path,
        'reliable_input': source == 'synthetic' or cfg['reliable_input'],
        'use_sim_time': IfCondition(LaunchConfiguration('use_sim_time')).evaluate(context),
    }
    nodes.append(Node(package=PKG, executable='cube_and_tower', remappings=remaps,
                      output='screen', parameters=[params]))
    if cfg['enable_dashboard'] and IfCondition(LaunchConfiguration('dashboard')).evaluate(context):
        # The original package already has a read-only PyQt dashboard. It accepts
        # topic overrides, so there is no need to copy it or depend on it for detection.
        nodes.append(Node(package='rgbd_cube_and_tower', executable='dashboard',
                          output='screen', parameters=[{
                              'enable_dashboard': True, 'refresh_hz': 30.0,
                              'annotated_topic': f'/{PKG}/annotated_image',
                              'detections_topic': f'/{PKG}/detections',
                              'matrix_topic': f'/{PKG}/object_matrix',
                              'depth_topic': dict(remaps).get(cfg['depth_topic'], cfg['depth_topic']),
                              'depth_min_m': cfg['depth_min_m'], 'depth_max_m': cfg['depth_max_m'],
                              'angle_unit': 'deg' if cfg['angle_in_degrees'] else 'rad',
                          }]))
    return nodes


def generate_launch_description():
    default = os.path.join(get_package_share_directory(PKG), 'config', 'cube_and_tower.json')
    return LaunchDescription([
        DeclareLaunchArgument('source', default_value='external',
                              choices=['external', 'realsense', 'synthetic'],
                              description='已启动的相机/rosbag、启动 D435 驱动，或运行合成相机'),
        DeclareLaunchArgument('config', default_value=default),
        DeclareLaunchArgument('color_profile', default_value='640x480x30'),
        DeclareLaunchArgument('depth_profile', default_value='848x480x30'),
        DeclareLaunchArgument('dashboard', default_value='false'),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        OpaqueFunction(function=_nodes),
    ])
