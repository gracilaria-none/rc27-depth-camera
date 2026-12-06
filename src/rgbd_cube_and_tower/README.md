# rgbd_cube_and_tower

> 独立的 ROS 2 **Humble**（Ubuntu 22.04）包，**不依赖其他包**：包内自带深度优先检测流程、
> 配置、监控界面。识别 **三类规定单立方体** + **叠放/完整塔**。
>
> 上游为 Jazzy/24.04，本包已移植到 Humble/22.04；移植改动见仓库根 README「22.04 移植说明」。

## 识别什么

**单立方体（原有三种，全部保留）**

| 类别 | 条件 |
|---|---|
| 红色立方体 | 边长 0.35 m |
| 蓝色立方体 | 边长 0.35 m |
| 红蓝混色立方体 | 边长 0.20 m |

**叠放（新增）**

| 类别 | 条件 |
|---|---|
| 蓝红叠放 | 两层 0.35 m：下蓝上红 |
| 红蓝叠放 | 两层 0.35 m：下红上蓝 |
| 蓝蓝叠放 | 两层 0.35 m：上下都蓝 |
| 红红叠放 | 两层 0.35 m：上下都红 |
| 红塔 | 0.35 + 0.35 + 0.20 m，**小立方体上半为红** |
| 蓝塔 | 0.35 + 0.35 + 0.20 m，**小立方体上半为蓝** |

其余（球体、未知形状、其他颜色、尺寸不符、高度对不上 0.70/0.90 m 的叠放）不发布。

> 只识别**单体或叠放**摆放的物体；上下层**不要求对齐**，允许横向偏差。

## 叠放怎么判

1. 深度优先分割得到连通域；高度 ≥ 0.55 m 的连通域进入叠放分支；
2. 按总高度分两层（0.70 m）或完整塔（0.90 m），容差 ±0.12 m；
3. 每层在自己的高度带里取 RGB 红蓝占比：
   - 两层：底层/顶层颜色 → 蓝红 / 红蓝 / 蓝蓝 / 红红；
   - 完整塔：底部两层记录颜色，**塔色由 0.20 m 小立方体的上半部分**
     （顶面 + 侧面上半，高度 0.80–0.90 m 带）决定；
4. 每层单独用面片 + 已知边长估中心（允许层间错位），
   叠放体中心 = 各层中心平均；距离 = 相机光心到该中心的直线距离。

单立方体仍走原来的完整流程（面片/球拟合 + 尺寸匹配 + 几何优先取色）。

## 构建

```bash
cd ~/Desktop/rc27-depth-camera        # 工作区根目录（= 分支根目录）
source /opt/ros/humble/setup.bash
colcon build --packages-select rgbd_cube_and_tower --symlink-install
source install/setup.bash
```

## 运行

```bash
ros2 launch rgbd_cube_and_tower cube_and_tower.launch.py
ros2 launch rgbd_cube_and_tower cube_and_tower.launch.py dashboard:=false
ros2 launch rgbd_cube_and_tower cube_and_tower.launch.py config:=/path/to/my.json
```

没接 D435 / 没装 `ros-humble-realsense2-camera` 时用 `camera:=false`
（launch 找不到驱动也会自动跳过相机节点，不会崩）：

```bash
ros2 launch rgbd_cube_and_tower cube_and_tower.launch.py camera:=false dashboard:=false
```

只跑节点：

```bash
ros2 run rgbd_cube_and_tower cube_and_tower --ros-args \
  -p config_file:=$PWD/src/rgbd_cube_and_tower/config/cube_and_tower.json
```

## 输入话题（Humble）

| 话题 | 类型 |
|---|---|
| `/camera/camera/color/image_raw` | `sensor_msgs/Image` |
| `/camera/camera/aligned_depth_to_color/image_raw` | `sensor_msgs/Image`（16UC1，mm，已对齐彩色） |
| `/camera/camera/color/camera_info` | `sensor_msgs/CameraInfo` |

## 话题（节点名 `rgbd_cube_and_tower`）

| 话题 | 类型 | 内容 |
|---|---|---|
| `/rgbd_cube_and_tower/detections` | `std_msgs/String` | JSON，含 `stack: {type, layers, tower_color, height_m}` |
| `/rgbd_cube_and_tower/object_matrix` | `Float64MultiArray` | N×3 `[类型码, 距离m, 角度]`，近→远 |
| `/rgbd_cube_and_tower/annotated_image` | `sensor_msgs/Image` | 标注图 |
| `/rgbd_cube_and_tower/markers` | `MarkerArray` | RViz 标记 |

矩阵类型码：1/2/3 单立方；20 蓝红、21 红蓝、22 蓝蓝、23 红红、24 红塔、25 蓝塔。

## 测试

```bash
python3 -m pytest src/rgbd_cube_and_tower/test -q    # 22 passed
```

覆盖：单立方体过滤器、叠放类型/高度/塔上半色、上下层横向错位、世界中心距离。
