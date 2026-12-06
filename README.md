# rgbd_cube_and_tower · 单立方体 + 叠放/塔

独立的 ROS 2（Jazzy）包（**不依赖其他包**）：识别三类规定单立方体，以及叠放/完整塔。

**单立方体**：红 0.35 m、蓝 0.35 m、红蓝混色 0.20 m。

**叠放**：蓝红、红蓝、蓝蓝、红红（两层各 0.35 m，允许上下层横向错位）；
红塔 / 蓝塔（0.35 + 0.35 + 0.20 m，塔色由顶部小立方体**上半**颜色决定）。

距离用已知边长逐层估计几何中心后取平均，不是可见表面的距离。

> 只识别单体或叠放摆放的物体；上下层不要求对齐。

## 构建运行

```bash
source /opt/ros/jazzy/setup.bash
colcon build --packages-select rgbd_cube_and_tower --symlink-install
source install/setup.bash
ros2 launch rgbd_cube_and_tower cube_and_tower.launch.py
```

D435 驱动安装/诊断资料见
[`rgbd_single_shape_detector` 分支](https://github.com/gracilaria-none/rc27-depth-camera/tree/rgbd_single_shape_detector)。

## 文档

- 包内说明：[`src/rgbd_cube_and_tower/README.md`](src/rgbd_cube_and_tower/README.md)
- 配置：[`src/rgbd_cube_and_tower/config/cube_and_tower.json`](src/rgbd_cube_and_tower/config/cube_and_tower.json)

## 测试

```bash
python3 -m pytest src/rgbd_cube_and_tower/test -q    # 22 passed
```
