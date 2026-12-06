# rgbd_cube_and_tower · 单立方体 + 叠放/塔

独立的 ROS 2 **Humble**（Ubuntu 22.04）包（**不依赖其他包**）：识别三类规定单立方体，以及叠放/完整塔。

> 本分支已从上游的 Jazzy/24.04 移植到 Humble/22.04，改动见文末「22.04 移植说明」。

**单立方体**：红 0.35 m、蓝 0.35 m、红蓝混色 0.20 m。

**叠放**：蓝红、红蓝、蓝蓝、红红（两层各 0.35 m，允许上下层横向错位）；
红塔 / 蓝塔（0.35 + 0.35 + 0.20 m，塔色由顶部小立方体**上半**颜色决定）。

距离用已知边长逐层估计几何中心后取平均，不是可见表面的距离。

> 只识别单体或叠放摆放的物体；上下层不要求对齐。

## 环境

| 项 | 本机实测版本 |
|---|---|
| 系统 | Ubuntu 22.04.5 LTS (x86_64) |
| ROS | ROS 2 Humble（`/opt/ros/humble`） |
| Python | 3.10.12 |
| Python 包 | numpy、opencv-python、PyQt5、PyYAML |
| 相机 | Intel RealSense D435（本机当前**未连接**） |

## 构建运行

```bash
cd ~/Desktop/rc27-depth-camera        # 工作区根目录（= 仓库分支根）
source /opt/ros/humble/setup.bash
colcon build --packages-select rgbd_cube_and_tower --symlink-install
source install/setup.bash
ros2 launch rgbd_cube_and_tower cube_and_tower.launch.py
```

接了 D435 且已装驱动（`sudo apt install ros-humble-realsense2-camera`）时，上面一条就够。

**没接相机 / 没装驱动**时，加 `camera:=false`，检测节点照常启动，等外部 RGB-D 话题：

```bash
ros2 launch rgbd_cube_and_tower cube_and_tower.launch.py camera:=false dashboard:=false
```

要看监控界面（需要图形会话）：去掉 `dashboard:=false` 即可；机器人上无显示器时保持关闭。

其它用法：

```bash
ros2 launch rgbd_cube_and_tower cube_and_tower.launch.py dashboard:=false
ros2 launch rgbd_cube_and_tower cube_and_tower.launch.py config:=/path/to/my.json
ros2 launch rgbd_cube_and_tower cube_and_tower.launch.py color_profile:=640x480x30 depth_profile:=848x480x30
```

只跑检测节点：

```bash
ros2 run rgbd_cube_and_tower cube_and_tower --ros-args \
  -p config_file:=$PWD/src/rgbd_cube_and_tower/config/cube_and_tower.json
```

## 输入话题

| 话题 | 类型 | 说明 |
|---|---|---|
| `/camera/camera/color/image_raw` | `sensor_msgs/Image` | 彩色图 |
| `/camera/camera/aligned_depth_to_color/image_raw` | `sensor_msgs/Image` | **对齐到彩色**的深度图（16UC1，mm） |
| `/camera/camera/color/camera_info` | `sensor_msgs/CameraInfo` | 内参 |

换驱动/换命名空间时只改 `config/cube_and_tower.json` 里这三个话题即可。

## 22.04 移植说明

从上游 Jazzy 分支移植到 Humble，实际改动只有三处：

1. **`message_filters.Subscriber` 的 QoS 改成关键字传参**（`detector_node.py`）。
   Humble 的 `Subscriber(*args, **kwargs)` 会把第 4 个位置参数原样转给
   `create_subscription(…, callback, qos_profile, …)`，位置传 QoS 会直接抛
   `TypeError: create_subscription() got multiple values for argument 'qos_profile'`，
   节点启动即崩。Jazzy 上位置传参可用，Humble 上必须
   `Subscriber(self, Image, topic, qos_profile=…)`。
2. **launch 不再硬依赖相机驱动**（`launch/cube_and_tower.launch.py`）。
   原版在生成 launch 描述时无条件 `get_package_share_directory('realsense2_camera')`，
   22.04 上没装 `ros-humble-realsense2-camera` 时 `ros2 launch` 直接
   `PackageNotFoundError` 退出。现在找不到驱动只打印一条提示并跳过相机节点，
   并新增 `camera:=true|false` 开关。
3. **`package.xml` 补运行时依赖**：`ament_index_python`、`launch`、`launch_ros`；
   相机驱动保留为 exec_depend 并注明可选。

另外：`setup.py`、`setup.cfg`、监控界面、检测算法、输出话题与类型码均未改动；
`humble` 版 `rs_launch.py` 的参数名（`rgb_camera.color_profile`、
`depth_module.depth_profile`、`align_depth.enable`、`enable_sync`、`pointcloud.enable`）
与原 launch 一致，无需改。

## 验证情况

- `colcon build --packages-select rgbd_cube_and_tower --symlink-install`：通过，无错误。
- `python3 -m pytest src/rgbd_cube_and_tower/test -q`：**22 passed**。
- 无相机启动：`camera:=false dashboard:=false` 下节点正常启动、平滑退出。
- 无相机数据通路：用合成 RGB-D（640→320×240，16UC1 mm，10 Hz）喂入，检测节点
  输出 `status: ok`，两个立方体 `cube/red 1.82 m`、`cube/blue 2.00 m`
  （几何真值 1.825 m / 2.017 m），`object_matrix` 同步发布；
  验证脚本为临时文件，未入库。
- **未验证**：D435 真机（本机无相机）、真实场地上的叠放/塔精度、监控界面实机显示。

## 测试

```bash
python3 -m pytest src/rgbd_cube_and_tower/test -q    # 22 passed
```

## 文档

- 包内说明：[`src/rgbd_cube_and_tower/README.md`](src/rgbd_cube_and_tower/README.md)
- 配置：[`src/rgbd_cube_and_tower/config/cube_and_tower.json`](src/rgbd_cube_and_tower/config/cube_and_tower.json)
- D435 驱动安装/诊断资料见
  [`rgbd_single_shape_detector` 分支](https://github.com/gracilaria-none/rc27-depth-camera/tree/rgbd_single_shape_detector)
