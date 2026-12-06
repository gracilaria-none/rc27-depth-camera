# rgbd_single_cube_only · 只认三类规定立方体

独立的 ROS 2（Jazzy）包：**不依赖其他包**，包内自带深度优先检测流程、配置、
监控界面与严格过滤器。只输出三类规定立方体：

| 类别 | 条件 |
|---|---|
| 红色立方体 | 边长 0.35 m |
| 蓝色立方体 | 边长 0.35 m |
| 红蓝混色立方体 | 边长 0.20 m |

球体、未知形状、其他颜色、尺寸对不上的物体全部丢弃。距离用**已知边长**估计立方体的
**几何中心**后计算（考虑物体转角），不是可见表面的距离。

> 只识别**单体摆放**的物体；两个方块叠放时点云会合并成一块、整摞被过滤。

## 构建运行

```bash
source /opt/ros/jazzy/setup.bash
colcon build --packages-select rgbd_single_cube_only --symlink-install
source install/setup.bash
ros2 launch rgbd_single_cube_only cube_only.launch.py
```

D435 驱动安装/诊断资料见
[`rgbd_single_shape_detector` 分支](https://github.com/gracilaria-none/rc27-depth-camera/tree/rgbd_single_shape_detector)。

## 文档

- 包内说明：[`src/rgbd_single_cube_only/README.md`](src/rgbd_single_cube_only/README.md)
- 配置：[`src/rgbd_single_cube_only/config/cube_only.json`](src/rgbd_single_cube_only/config/cube_only.json)

## 测试

```bash
python3 -m pytest src/rgbd_single_cube_only/test -q    # 10 passed
```
