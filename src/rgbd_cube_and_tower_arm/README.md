# rgbd_cube_and_tower_arm

安装于四轴机械臂末端的 ROS 2 Jazzy 立方体与塔检测包。检测节点、合成相机和 PyQt5 监控窗口均由 ARM 包独立提供。

## 没有相机时先看演示

构建只需选择 ARM 包。窗口需要 `python3-pyqt5`，只有可选的 `benchmark --compare` 需要额外安装旧版基线包。

```bash
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install --packages-select rgbd_cube_and_tower_arm
source install/setup.bash
ros2 launch rgbd_cube_and_tower_arm cube_and_tower.launch.py source:=synthetic
```

模拟相机会先生成 60 帧画面，约需几秒钟。预生成完成后以 30 Hz 循环发布。画面包含红色大方块、蓝塔和双色小方块，地面有红蓝干扰色块。移动轨迹包含平移、俯仰、偏航和横滚。演示的三个输入话题都映射到 `/rgbd_cube_and_tower_arm/sim/` 下，建议用上面的 launch 命令启动。

模拟模式按渲染时的相机轨迹，在独立的 `/rgbd_cube_and_tower_arm/sim/camera_transform` 话题发送同步位姿。模拟矩阵以 `sim_base` 为基准，不使用真实关节反馈。实机模式不会使用模拟位姿。

## 四轴机械臂

启动时默认运行独立的 `arm_state` 节点。它只读取反馈，不控制机械臂。传 `arm:=false` 可跳过该节点。
也可以单独运行 `ros2 run rgbd_cube_and_tower_arm arm_state`。关节节点和检测节点互不等待。

在 [arm.json](config/arm.json) 中填写下表参数。修改配置后重新启动使用它的节点，启动文件可传 `arm_config:=/绝对路径/arm.json`。
单独启动时使用 `--ros-args -p arm_config:=/绝对路径/arm.json`。

| 参数 | 约定 |
|---|---|
| `joint_topic` | 默认 `/joint_states`，消息为 `sensor_msgs/msg/JointState`，同一帧包含四个轴的角度 |
| `joint_names` | 按 J1 底座、J2 肩、J3 肘、J4 腕排列，默认 `joint1` 至 `joint4`，须匹配驱动名称 |
| `direction`、`zero_rad` | 每轴计算角为 `direction × (position − zero_rad)`，方向取 1 或 −1，零位使用弧度 |
| `H_m` | 底座原点到肩轴中心的竖直高度，单位米，J2 位于 J1 正上方 |
| `L1_m`、`L2_m`、`L3_m` | 从肩到肘、肘到腕、腕到相机安装面的长度，单位米 |
| `camera_xyz_m` | 从安装面原点到彩色光心的偏移，在安装面坐标系中按 X、Y、Z 排列，单位米 |
| `camera_rpy_rad` | 彩色光学坐标系相对安装面的固定轴滚转、俯仰、偏航，单位弧度，旋转矩阵为 Rz(yaw) Ry(pitch) Rx(roll) |
| `base_frame`、`camera_frame` | 底座和相机光学坐标系名称，须与实际装配及彩色图坐标系一致 |

底座原点取 J1 轴与地面的交点，+X 向前、+Y 向左、+Z 向上。各轴归零时三段连杆沿 +X 伸直，安装面坐标轴与底座一致。J1 绕 +Z 旋转，正方向从 +X 转向 +Y。J2 到 J4 绕随底座转动的局部 −Y 轴抬起，三个角依次累加。末端相机的光学轴为 +Z，相机图像右方为 +X，下方为 +Y。安装偏移与角度必须按实际安装填写。

- `/rgbd_cube_and_tower_arm/joint_angles` 发布按 J1 到 J4 排序的原始弧度值，类型为 `sensor_msgs/msg/JointState`。忽略额外关节，跳过缺轴、重名、位置数量错误及非有限角度。
- `/rgbd_cube_and_tower_arm/camera_transform` 发布将相机光学系坐标变换到底座系的 `geometry_msgs/msg/TransformStamped`，沿用关节时间戳。任一长度或安装外参为 `null` 时仅发布角度。该节点不写入全局 TF 树。

```bash
ros2 topic echo /rgbd_cube_and_tower_arm/joint_angles --once
ros2 topic echo /rgbd_cube_and_tower_arm/camera_transform --once
```

## ARM 监控窗口

三种 launch 模式默认开窗。传入 `dashboard:=false` 或在 JSON 中设置 `"enable_dashboard": false` 可关闭自动启动。
无桌面时跳过显示。已有检测节点和默认实机输入时，可以单独运行 `ros2 run rgbd_cube_and_tower_arm dashboard`；
使用自定义配置时给窗口也传入 `--ros-args -p config_file:=/绝对路径/配置.json`。

窗口进程订阅彩色、对齐深度和 ARM 的 `detections`、`object_matrix`，请保留这两个结果发布开关。
窗口按彩色帧时间戳匹配检测结果，本地绘制标注，不订阅 `annotated_image`，不会要求检测线程额外绘图。
在 Linux 上只降低窗口进程的调度优先级（nice +10），不改变识别或相机进程的优先级。
匹配失败时显示原图，矩阵无时间戳，显示最近收到的结果。界面约 15 Hz 刷新，底栏显示最近一秒各路接收帧数。
暂停或关闭窗口不会停止识别。地面拟合耗时已包含在检测耗时中，未找到支撑面或深度不足时显示提示。

为避免多个本机进程订阅大图时共享内存不足，使用默认 Fast DDS 时，launch 为其启动的相机和检测发布进程加载
[`arm_images.xml`](config/arm_images.xml)，提供 16 MiB 的共享内存段。已有自定义 DDS 配置时不覆盖。
此设置不修改系统环境或已运行的外部相机。若外部相机以 Reliable 发布三路数据，可在 ARM 配置中设置
`"reliable_input": true`；Best Effort 发布端则保持默认。

可在另一个已加载工作区的终端检查输出：

```bash
ros2 topic hz /rgbd_cube_and_tower_arm/detections
ros2 topic echo /rgbd_cube_and_tower_arm/object_matrix --once
```

构建使用 C++17、OpenCV、`ament_cmake_python` 和 `pybind11_vendor`。默认采用 Release。ROS 节点使用 `rclpy`、`cv_bridge` 和 `message_filters`。依赖列表见 [package.xml](package.xml)。

## 接入实机或录包

使用 D435 时需要安装 `realsense2_camera`。下列命令会同时启动驱动，打开帧同步和深度对齐，默认彩色流为 640×480×30，深度流为 848×480×30。可通过 `color_profile` 和 `depth_profile` 调整。

```bash
ros2 launch rgbd_cube_and_tower_arm cube_and_tower.launch.py source:=realsense dashboard:=true
```

如果驱动已在运行，使用默认的 `source:=external`。也可用此模式订阅 rosbag，使用模拟时钟时同时给 launch 传 `use_sim_time:=true` 并用 `ros2 bag play <目录> --clock` 回放。

```bash
ros2 launch rgbd_cube_and_tower_arm cube_and_tower.launch.py source:=external
# 或直接运行检测节点并覆盖参数
ros2 run rgbd_cube_and_tower_arm cube_and_tower --ros-args -p sync_slop_s:=0.012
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

默认节点名为 `rgbd_cube_and_tower_arm`。以下相对话题均以 `/rgbd_cube_and_tower_arm/` 开头。

| 话题 | 类型 | 内容 |
|---|---|---|
| `detections` | `std_msgs/String` | JSON，原图时间戳、坐标系、内参、计数、状态、统计和物体列表 |
| `object_matrix` | `std_msgs/Float64MultiArray` | 按 J1 水平距离升序的 N×3 矩阵，每行 `[类型码, 水平距离（米）, 底座方位角]` |
| `annotated_image` | `sensor_msgs/Image` | BGR8 标注图，沿用彩色帧时间戳 |
| `markers` | `visualization_msgs/MarkerArray` | RViz 包围盒与文字标记，沿用彩色帧坐标系 |
| `debug/color_mask` | `sensor_msgs/Image` | 可选的全图颜色掩膜，默认关闭 |

图像和标记仅在有订阅者时生成。JSON 中 `stats.total_ms` 为检测核心耗时，`queue_ms` 为本机排队时间，`pair_delta_ms` 为配对时间差，`local_ms` 计至检测完成。`overwritten`、`out_of_order` 和 `expired` 分别累计等待槽覆盖、重复或乱序、超时丢弃。未配对的输入和 DDS 丢包不计入这三个数。

### 底座矩阵

每帧在已收到的相机位姿中选择与彩色图像时间戳最接近的一条，不等待新关节反馈。图像和关节必须使用同一时钟。检测节点和关节节点应使用同一份 `arm.json`。在 [cube_and_tower.json](config/cube_and_tower.json) 中可调整以下参数。

| 参数 | 默认值 | 含义 |
|---|---:|---|
| `pose_tolerance_s` | 0.05 | 图像与位姿的最大时间差（秒），运动较快时建议根据关节发布频率缩小 |
| `ground_tolerance_m` | 0.05 | J1 轴与地面交点相对底座原点的最大高度误差（米） |
| `ground_tilt_deg` | 10 | 地面法向与底座 +Z 的最大夹角（度） |
| `angle_in_degrees` | false | 默认以弧度发布方位角，设为 true 时使用度 |

程序将拟合出的支撑面变换到底座系，从满足高度和法向约束的平面中选择与 J1 原点最接近的一面。将物体三维中心正交投影到该平面，以 J1 轴与地面交点为原点。底座 +X 在地面上的投影为零度，朝 +Y 旋转为正，方位角范围为 −π 至 π。物体恰在轴线上时方位角记为零。矩阵按水平距离从小到大排序。

`detections` 的 `centroid` 和 `distance_m` 保持相机坐标及相机斜距，便于与监控窗口上方的目标表核对。下方矩阵使用底座坐标。对象编号仅在单帧内有效。

当 `stats.matrix_status` 为 `ok` 时，矩阵有效。以下情形发送空的 0×3 矩阵，仍可检查检测详情。

- `uncalibrated` 表示尺寸或安装外参尚未填全。
- `no_pose`、`pose_out_of_sync` 表示没有匹配的位姿或时间差过大。可检查 `stats.pose_delta_ms`（位姿时间减去图像时间）。
- `frame_mismatch`、`invalid_stamp` 表示彩色光学坐标系名称不匹配或图像时间戳无效。
- `no_ground`、`no_objects` 表示缺少有效地面或未检出目标。

完全断流时没有新矩阵，接收端需对消息到达时间设置超时。

## 可复现的验收

以下命令在工作区根目录、已加载安装环境的终端运行。流测试自行启动和关闭合成源、检测器及可选监控窗口，默认只进行本机通信，请选用空闲的 `ROS_DOMAIN_ID`。

```bash
colcon test --packages-select rgbd_cube_and_tower_arm --return-code-on-test-failure
colcon test-result --test-result-base build/rgbd_cube_and_tower_arm/test_results --verbose
ros2 run rgbd_cube_and_tower_arm benchmark --frames 120 --check
ROS_DOMAIN_ID=104 python3 src/rgbd_cube_and_tower_arm/test/check_stream.py --frames 300
QT_QPA_PLATFORM=offscreen ROS_DOMAIN_ID=105 python3 src/rgbd_cube_and_tower_arm/test/check_stream.py --dashboard --frames 300
```

离线基准覆盖九类目标、错位、多目标和空场，检查每帧类型及数量、相机测距误差 ≤ 5 cm、P95 < 33.33 ms。模拟结果不含相机曝光和 USB 传输。请使用真实连杆长度、关节读数和实测光心外参做实机校准。
