# rgbd_cube_and_tower_rt

面向移动相机的 ROS 2 Jazzy 立方体与塔检测包。检测节点与合成相机可独立运行。`dashboard:=true` 复用同一工作区原包的 Qt 监控面板，`benchmark --compare` 会调用原包作为基线。两个功能均为可选项。

## 没有相机时先看演示

本分支只含 RT 包，构建只需选它。`dashboard:=true`（复用原包 Qt 面板）和
`benchmark --compare`（原包基线）是可选项：需要把原包 `rgbd_cube_and_tower`
也 clone 到同一工作区的 `src/` 下，再一起构建。

```bash
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install --packages-select rgbd_cube_and_tower_rt
source install/setup.bash
ros2 launch rgbd_cube_and_tower_rt cube_and_tower.launch.py source:=synthetic
```

模拟相机会先生成 60 帧画面，约需几秒钟。预生成完成后以 30 Hz 循环发布。画面包含红色大方块、蓝塔和双色小方块，地面有红蓝干扰色块。移动轨迹包含平移、俯仰、偏航和横滚。演示的三个输入话题都映射到 `/rgbd_cube_and_tower_rt/sim/` 下，建议用上面的 launch 命令启动。

默认不开界面（`dashboard:=false`）；要界面时加 `dashboard:=true`（需原包），否则在另一个已加载工作区的终端检查输出。

```bash
ros2 topic hz /rgbd_cube_and_tower_rt/detections
ros2 topic echo /rgbd_cube_and_tower_rt/object_matrix --once
```

构建使用 C++17、OpenCV、`ament_cmake_python` 和 `pybind11_vendor`。默认采用 Release。ROS 节点使用 `rclpy`、`cv_bridge` 和 `message_filters`。依赖列表见 [package.xml](package.xml)。

## 接入实机或录包

使用 D435 时需要安装 `realsense2_camera`。下列命令会同时启动驱动，打开帧同步和深度对齐，默认彩色流为 640×480×30，深度流为 848×480×30。可通过 `color_profile` 和 `depth_profile` 调整。

```bash
ros2 launch rgbd_cube_and_tower_rt cube_and_tower.launch.py source:=realsense dashboard:=true
```

如果驱动已在运行，使用默认的 `source:=external`。也可用此模式订阅 rosbag，使用模拟时钟时同时给 launch 传 `use_sim_time:=true` 并用 `ros2 bag play <目录> --clock` 回放。

```bash
ros2 launch rgbd_cube_and_tower_rt cube_and_tower.launch.py source:=external
# 或直接运行检测节点并覆盖参数
ros2 run rgbd_cube_and_tower_rt cube_and_tower --ros-args -p sync_slop_s:=0.012
```

| 默认输入话题 | 数据要求 |
|---|---|
| `/camera/camera/color/image_raw` | 可转换为 RGB8 的彩色图 |
| `/camera/camera/aligned_depth_to_color/image_raw` | 与彩色图同分辨率且已对齐。16UC1 / mono16 默认毫米，32FC1 默认米 |
| `/camera/camera/color/camera_info` | 彩色内参，优先 P，回退 K。分辨率变化时按比例缩放 |

配置见 [cube_and_tower.json](config/cube_and_tower.json)。可用 `config:=/绝对路径/文件.json` 指定部分键，或用 `-p config_file:=/绝对路径/文件.json` 运行节点。ROS 启动参数覆盖 JSON。支持原包随附的严格配置文件，其他自定义配置需核对键名。只实现 `depth` 严格模式，取消原 10 Hz 定时器及旧的 `processing_rate_hz` 配置。未知 JSON 键会报错。

- `sync_slop_s` 默认 0.012 秒。RGB 和深度相差超过配对窗口时不会交给检测器。若有图像却没有输出，先检查时间戳、内参和对齐深度话题。
- `reliable_input` 对实机和外部输入默认关闭，按 Best Effort 订阅。只有三路发布端都支持 Reliable 时才开启。合成模式自动启用 Reliable。
- 单独的检测线程只保留一对待处理图像，允许正在计算的一帧完成。`max_frame_age_ms` 默认 100，按本机单调时钟从配对完成计到检测完成，超限则丢弃，设为 0 关闭。该值不含采集、传输和配对等待。
- 深度有效范围默认 0.05–3.0 m。`support_stride` 默认 4，支撑面只占视野一小部分时可改为 2 或 1 并复测速度。`depth_scale` 为 0 时按编码自动选择单位，正值会乘到原始深度上。

## 检测逻辑与输出

1. 每帧从深度图采样，用 RANSAC 和最小二乘拟合支撑面，检查法向、跨度和连通性。多个平台按各自覆盖范围选择点下方最近的支撑面。移动时逐帧更新法向，丢失地面时输出空结果。
2. 原分辨率按高度筛选、闭运算、三维跳变和连通域分割。C++ 直接读取深度图，按需反投影。颜色只在候选像素中统计。
3. 单体用主面片的最小外接矩形估边长，并结合平面覆盖率、球拟合和红蓝占比判定。0.20 m 小方块只露一个红面或蓝面也可按尺寸判为混色。无颜色证据时拒绝。球拟合只用于有曲面迹象的单体，采用代数最小二乘。面片拟合每层最多取 3000 点。置信度和 `shape_debug` 字段较原包精简。
4. 高度达到 0.55 m 的候选进入叠放分支，按最接近的 0.70 m 或 0.90 m 分类，容差 ±0.12 m。完整塔按小方块上半部取色。0.70 m 的水平接缝局部放宽跳变阈值，估计塔顶中心时避开接缝上方 12 mm。各层分别按已知边长和可见面求中心，再取平均，允许层间横向错位。

| 矩阵类型码 | 含义 |
|---|---|
| 1 / 2 / 3 | 红 0.35 m / 蓝 0.35 m / 红蓝混色 0.20 m |
| 20 / 21 / 22 / 23 | 从下到上依次为蓝红 / 红蓝 / 蓝蓝 / 红红 |
| 24 / 25 | 红塔 / 蓝塔 |

默认节点名为 `rgbd_cube_and_tower_rt`。以下相对话题均以 `/rgbd_cube_and_tower_rt/` 开头。

| 话题 | 类型 | 内容 |
|---|---|---|
| `detections` | `std_msgs/String` | JSON，原图时间戳、坐标系、内参、计数、状态、统计和物体列表 |
| `object_matrix` | `std_msgs/Float64MultiArray` | 由近及远的 N×3 矩阵，每行 `[类型码, 中心距离m, 水平角]` |
| `annotated_image` | `sensor_msgs/Image` | BGR8 标注图，沿用彩色帧时间戳 |
| `markers` | `visualization_msgs/MarkerArray` | RViz 包围盒与文字标记，沿用彩色帧坐标系 |
| `debug/color_mask` | `sensor_msgs/Image` | 可选的全图颜色掩膜，默认关闭 |

图像和标记仅在有订阅者时生成。JSON 中 `stats.total_ms` 为检测核心耗时，`queue_ms` 为本机排队时间，`pair_delta_ms` 为配对时间差，`local_ms` 计至检测完成。`overwritten`、`out_of_order` 和 `expired` 分别累计等待槽覆盖、重复或乱序、超时丢弃。未配对的输入和 DDS 丢包不计入这三个数。

距离和三维中心在**当前相机光学坐标系**中计算。水平角以相机 +X 在支撑面上的投影为零，朝相机前方为正，默认弧度，可设置 `angle_in_degrees` 和 `angle_reference_deg`。编号仅在单帧内有效。需要世界坐标或跨帧目标跟踪时，需另接位姿来源和跟踪器。

## 可复现的验收

以下命令在工作区根目录、已加载安装环境的终端运行。`--compare` 需要构建原包。流测试自行启动、订阅并关闭两个节点，默认只进行本机通信，请选用空闲的 `ROS_DOMAIN_ID`。

```bash
colcon test --packages-select rgbd_cube_and_tower_rt --return-code-on-test-failure
colcon test-result --test-result-base build/rgbd_cube_and_tower_rt/test_results --verbose
ros2 run rgbd_cube_and_tower_rt benchmark --compare --frames 120 --check
ROS_DOMAIN_ID=104 python3 src/rgbd_cube_and_tower_rt/test/check_stream.py --frames 300
QT_QPA_PLATFORM=offscreen ROS_DOMAIN_ID=105 python3 src/rgbd_cube_and_tower_rt/test/check_stream.py --dashboard --frames 300
```

本机 Intel Core Ultra 5 226V，ROS 2 Jazzy，OpenCV 4.6，Release。离线比较对两个检测器输入相同的 120 帧 640×480 RGB 和米制深度图。场景循环覆盖九类目标、15 厘米错位、三目标同屏和空场，含 2 mm 标准差的深度噪声及 1% 随机空洞。各预热 3 帧，交替执行顺序，不跳帧。计时包含候选处理、分类、估距及严格过滤，排除渲染、ROS 通信和绘图。

| 检测核心 | 平均 | P50 | P95 | 类别及数量完全匹配 |
|---|---:|---:|---:|---:|
| 原包 | 128.40 ms | 130.92 ms | 179.89 ms | 96/120 |
| 新包 | 5.80 ms | 5.84 ms | 9.39 ms | 120/120 |

该轮按总检测耗时计算为 **22.15 倍**。新包在本组合成数据上匹配目标的最大距离误差为 8.4 mm。`--check` 检查每帧类型及数量、距离误差 ≤ 5 cm、P95 < 33.33 ms。加 `--compare` 时还检查加速比 ≥ 10。

ROS 独立进程测试使用三目标循环序列，预热 10 帧，开启离屏 Qt 监控后采集 300 帧，测得 **29.70 Hz**。合成图像加时间戳至接收 JSON 的延迟 P50 为 18.82 ms、P95 为 29.87 ms，300 帧均匹配到标注图与标记。此项不含相机曝光、USB、深度对齐及屏幕实际刷新。吞吐与延迟会随硬件、分辨率、候选数量和 DDS 配置变化。

**尚未使用真实深度相机测试。** 接机后先检查三路话题和时间戳，再分别做静止、平移和转动测试。优先确认运动模糊、深度边缘空洞、彩深错位、遮挡以及地面离开视野时的行为。相机无法看到足够的支撑面时，节点可报告 `no_support_plane` 或 `not_enough_depth`。完全断流时不会生成新结果，下游应按时间戳判断数据是否过期。
