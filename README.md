# rgbd_cube_and_tower_rt · 移动相机实时版

C++/pybind11 + Python 的 ROS 2（Jazzy）包：面向**移动相机**的深度优先 RGB-D
立方体 / 叠放 / 塔检测；无相机时用合成相机演示。

- 单立方体：红 0.35 m、蓝 0.35 m、红蓝混色 0.20 m；
- 叠放：蓝红 / 红蓝 / 蓝蓝 / 红红（两层各 0.35 m）；
- 完整塔：0.35 + 0.35 + 0.20 m，塔色由 0.20 m 小立方体**上半**决定；
- 移动相机：逐帧更新支撑面法向、RGB/深度时间戳配对、只保留最新待处理帧；
- 合成相机：`source:=synthetic` 无相机演示。

## 构建运行

```bash
source /opt/ros/jazzy/setup.bash
colcon build --packages-select rgbd_cube_and_tower_rt --symlink-install
source install/setup.bash

# 无相机演示
ros2 launch rgbd_cube_and_tower_rt cube_and_tower.launch.py source:=synthetic

# D435 实机
ros2 launch rgbd_cube_and_tower_rt cube_and_tower.launch.py source:=realsense
```

`dashboard:=true`（复用原包 Qt 面板）和 `benchmark --compare`（原包基线）是可选项：
需要把 `rgbd_cube_and_tower` 也 clone 到同一工作区的 `src/` 下，再一起构建。

## 文档

- 包内说明：[`src/rgbd_cube_and_tower_rt/README.md`](src/rgbd_cube_and_tower_rt/README.md)
- 配置：[`src/rgbd_cube_and_tower_rt/config/cube_and_tower.json`](src/rgbd_cube_and_tower_rt/config/cube_and_tower.json)

## 测试

```bash
colcon test --packages-select rgbd_cube_and_tower_rt
```
