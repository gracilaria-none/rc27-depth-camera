# rc27-depth-camera · RGB-D 视觉识别

ROBOCON 2026「女娲补天」视觉识别项目，使用 Intel RealSense D435 和 ROS 2 检测方块、球体、叠放与塔。

**`main` 只维护分支目录。** 每个代码分支的根目录都是 ROS 2 工作区。先按场景选择分支，再构建对应的包。表中的包名直接链接到该版本的使用说明。

## 选择版本

| 使用场景 | Git 分支 | ROS 2 包与文档 |
| --- | --- | --- |
| 相机装在四轴机械臂末端，需要物体到 J1 轴的水平距离和底座方位角 | [`codex/rgbd_cube_and_tower_arm`](https://github.com/gracilaria-none/rc27-depth-camera/tree/codex/rgbd_cube_and_tower_arm) | [`rgbd_cube_and_tower_arm`](https://github.com/gracilaria-none/rc27-depth-camera/blob/codex/rgbd_cube_and_tower_arm/src/rgbd_cube_and_tower_arm/README.md) |
| 视野内看不到地面，能看到目标的红蓝颜色和轮廓 | [`codex/rgbd_cube_and_tower_free`](https://github.com/gracilaria-none/rc27-depth-camera/tree/codex/rgbd_cube_and_tower_free) | [`rgbd_cube_and_tower_free`](https://github.com/gracilaria-none/rc27-depth-camera/blob/codex/rgbd_cube_and_tower_free/src/rgbd_cube_and_tower_free/README.md) |
| 相机移动，能看到足够大的支撑面，需要实时检测 | [`rgbd_cube_and_tower_rt`](https://github.com/gracilaria-none/rc27-depth-camera/tree/rgbd_cube_and_tower_rt) | [`rgbd_cube_and_tower_rt`](https://github.com/gracilaria-none/rc27-depth-camera/blob/rgbd_cube_and_tower_rt/src/rgbd_cube_and_tower_rt/README.md) |
| 识别单立方体、两层叠放和完整塔，使用 ROS 2 Jazzy | [`rgbd_cube_and_tower`](https://github.com/gracilaria-none/rc27-depth-camera/tree/rgbd_cube_and_tower) | [`rgbd_cube_and_tower`](https://github.com/gracilaria-none/rc27-depth-camera/blob/rgbd_cube_and_tower/src/rgbd_cube_and_tower/README.md) |
| 在 Ubuntu 22.04 / ROS 2 Humble 上识别单立方体、叠放和塔 | [`rgbd_cube_and_tower_22.04`](https://github.com/gracilaria-none/rc27-depth-camera/tree/rgbd_cube_and_tower_22.04) | [`rgbd_cube_and_tower`](https://github.com/gracilaria-none/rc27-depth-camera/blob/rgbd_cube_and_tower_22.04/src/rgbd_cube_and_tower/README.md) |
| 只接受三类规定尺寸的单立方体，过滤球体和未知目标 | [`rgbd_single_cube_only`](https://github.com/gracilaria-none/rc27-depth-camera/tree/rgbd_single_cube_only) | [`rgbd_single_cube_only`](https://github.com/gracilaria-none/rc27-depth-camera/blob/rgbd_single_cube_only/src/rgbd_single_cube_only/README.md) |
| 区分单独摆放的方块和球体，或查阅 [D435 安装与诊断资料](https://github.com/gracilaria-none/rc27-depth-camera/blob/rgbd_single_shape_detector/README.md) | [`rgbd_single_shape_detector`](https://github.com/gracilaria-none/rc27-depth-camera/tree/rgbd_single_shape_detector) | [`rgbd_shape_detector`](https://github.com/gracilaria-none/rc27-depth-camera/blob/rgbd_single_shape_detector/src/rgbd_shape_detector/README.md) |

## 快速启动

### 无硬件演示

以下示例启动 ARM 版的合成相机、检测节点和监控窗口。需要 ROS 2 Jazzy、colcon、OpenCV、NumPy、pybind11 和 [包依赖](https://github.com/gracilaria-none/rc27-depth-camera/blob/codex/rgbd_cube_and_tower_arm/src/rgbd_cube_and_tower_arm/package.xml)。显示窗口还需要图形桌面和 `python3-pyqt5`。

```bash
git clone --branch codex/rgbd_cube_and_tower_arm --single-branch \
  https://github.com/gracilaria-none/rc27-depth-camera.git rc27-arm
cd rc27-arm
source /opt/ros/jazzy/setup.bash
colcon build --packages-select rgbd_cube_and_tower_arm --symlink-install
source install/setup.bash
ros2 launch rgbd_cube_and_tower_arm cube_and_tower.launch.py source:=synthetic
```

首次启动需等待几秒生成画面。应能看到红色大方块、蓝塔和混色小方块。模拟模式使用渲染轨迹提供的同步位姿，矩阵以 `sim_base` 为基准，无需连接机械臂。无桌面时可在启动命令末尾加 `dashboard:=false`。

在另一个终端进入同一工作区，查看一帧结果。

```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 topic echo /rgbd_cube_and_tower_arm/object_matrix --once
ros2 topic echo /rgbd_cube_and_tower_arm/detections --once
```

### 构建其他版本

从选型表复制分支名和包名，分别填到下面的 `branch` 和 `pkg`。示例选择 free 版。每次克隆使用新的目录，避免混用不同分支的构建产物。

```bash
branch=codex/rgbd_cube_and_tower_free
pkg=rgbd_cube_and_tower_free
git clone --branch "$branch" --single-branch \
  https://github.com/gracilaria-none/rc27-depth-camera.git "rc27-${branch##*/}"
cd "rc27-${branch##*/}"
source /opt/ros/jazzy/setup.bash
colcon build --packages-select "$pkg" --symlink-install
source install/setup.bash
```

Ubuntu 22.04 分支请将环境命令换成 `source /opt/ros/humble/setup.bash`。该分支的包名仍是 `rgbd_cube_and_tower`。

| 版本 | 构建后执行一条对应的启动命令 |
| --- | --- |
| free · 无地面演示 | `ros2 launch rgbd_cube_and_tower_free cube_and_tower.launch.py source:=synthetic` |
| RT · 移动相机演示 | `ros2 launch rgbd_cube_and_tower_rt cube_and_tower.launch.py source:=synthetic` |
| 叠放与塔 · Jazzy / Humble 实机 | `ros2 launch rgbd_cube_and_tower cube_and_tower.launch.py` |
| 单立方体严格版 · 实机 | `ros2 launch rgbd_single_cube_only cube_only.launch.py` |
| 方块与球体 · 实机 | `ros2 launch rgbd_shape_detector camera_with_detector.launch.py` |
| 方块与球体 · 模拟 | `ros2 launch rgbd_shape_detector demo_sim.launch.py` |

### 连接 D435

ARM、free、RT 三个版本使用相同的 `source` 参数。切换输入时先停止原检测实例，避免同一话题出现多个结果发布者。

| 情况 | 启动参数 | 行为 |
| --- | --- | --- |
| 相机驱动已经运行，或正在回放 RGB-D 数据 | `source:=external`（默认） | 订阅现有图像和内参，保持相机运行 |
| 希望由 launch 启动 D435 | `source:=realsense` | 需要 `realsense2_camera`，自动开启深度对齐 |
| 无相机 | `source:=synthetic` | 使用包内合成场景 |

外部输入默认订阅 `/camera/camera/color/image_raw`、`/camera/camera/aligned_depth_to_color/image_raw` 和 `/camera/camera/color/camera_info`。深度图须对齐到彩色图，`16UC1` 默认毫米，`32FC1` 默认米。话题名不一致时，通过 `config:=/绝对路径/配置.json` 覆盖输入配置。

## 识别范围与输出

**先确认距离的参考点。** ARM 版的矩阵用于底座定位，RT 和 free 版的矩阵用于相机测距。三者均发布 `std_msgs/msg/Float64MultiArray`，每个物体占一行，按第二列从小到大排序。

| 矩阵话题 | 第一列 | 第二列（米） | 第三列（默认弧度） |
| --- | --- | --- | --- |
| `/rgbd_cube_and_tower_arm/object_matrix` | 类型码 | 物体中心的地面投影与 J1 轴心之间的距离 | 底座方位角，+X 为零，向 +Y 为正 |
| `/rgbd_cube_and_tower_rt/object_matrix` | 类型码 | 相机光心到物体中心的直线距离 | 以相机 +X 在支撑面上的投影为零，朝前为正 |
| `/rgbd_cube_and_tower_free/object_matrix` | 类型码 | 相机光心到物体中心的直线距离 | 根据目标估计局部水平面，以相机 +X 的投影为零 |

### 立方体与塔的类型码

下表适用于叠放与塔的 Jazzy、Humble、RT、free 和 ARM 版本。两层的颜色顺序均为**从下到上**。

| 类型码 | 目标 | 判定依据 |
| --- | --- | --- |
| 1 / 2 | 红色 / 蓝色单立方体 | 边长 0.35 m |
| 3 | 红蓝混色单立方体 | 边长 0.20 m |
| 20 / 21 | 蓝红 / 红蓝叠放 | 两个 0.35 m 立方体 |
| 22 / 23 | 蓝蓝 / 红红叠放 | 两个 0.35 m 立方体 |
| 24 / 25 | 红塔 / 蓝塔 | 两个 0.35 m 立方体上放一个 0.20 m 小立方体，塔色取小立方体上半部 |

基础叠放版允许上下层横向错位，分别估计各层几何中心后取平均。严格单立方体版只输出 1、2、3，使用已知边长和可见面估算中心。方块与球体版只处理单独摆放的物体，类型码请查阅该包文档。

| 其他版本 | 矩阵话题 | 说明 |
| --- | --- | --- |
| 叠放与塔（Jazzy / Humble） | `/rgbd_cube_and_tower/object_matrix` | 相机光心到各层平均中心的直线距离 |
| 单立方体严格版 | `/rgbd_cube_only/object_matrix` | 只保留颜色和尺寸符合规定的单体，配置见 [cube_only.json](https://github.com/gracilaria-none/rc27-depth-camera/blob/rgbd_single_cube_only/src/rgbd_single_cube_only/config/cube_only.json) |
| 方块与球体 | `/rgbd_shape_detector/object_matrix` | 比较球模型与面片模型残差，叠放目标可能被整体过滤，详见[程序检查报告](https://github.com/gracilaria-none/rc27-depth-camera/blob/rgbd_single_shape_detector/src/rgbd_shape_detector/reports/program-check/logic-runtime.md) |

### 选用 RT 或 free 时的注意事项

- **RT** 每帧从深度图拟合支撑面，只保留最新待处理帧。看不到足够大的支撑面时可能返回 `no_support_plane`。检测和合成相机可独立运行。已发布版本默认不开窗口，`dashboard:=true` 和 `benchmark --compare` 需要额外安装基础包 `rgbd_cube_and_tower`。
- **free** 从红蓝颜色和有效深度提取前景，用目标表面估计竖直方向，无需地面或预先测量相机高度。暗光、轮廓截断、相机大幅侧翻或俯视会影响识别。已发布版本可通过 `detections`、`object_matrix` 和 `annotated_image` 查看结果。

## ARM 实机配置

机械臂由一个竖直回转轴 J1 和三个互相平行的水平轴 J2、J3、J4 组成，相机固定在末端。独立的 `arm_state` 节点只读取关节反馈，不发送运动指令。

1. 在 [arm.json](https://github.com/gracilaria-none/rc27-depth-camera/blob/codex/rgbd_cube_and_tower_arm/src/rgbd_cube_and_tower_arm/config/arm.json) 中设置 `joint_topic` 和 `joint_names`。默认订阅 `/joint_states`，每条 `sensor_msgs/msg/JointState` 消息须包含四个关节的位置，单位为弧度。
2. 填写下表中的实际尺寸与外参。以 J1 轴与地面交点为底座原点，+X 向前、+Y 向左、+Z 向上。零位时三段连杆沿 +X 伸直，J2 至 J4 抬臂为正。
3. 确认彩色图与关节反馈使用同一时钟，`camera_frame` 与彩色图的光学坐标系名称一致。若驱动已运行，使用下方的外部输入命令。

| 参数 | 对应实物 |
| --- | --- |
| `H_m` | 底座原点到肩轴 J2 的竖直高度 |
| `L1_m`、`L2_m`、`L3_m` | 肩到肘、肘到腕、腕到相机安装面的长度，单位米 |
| `direction`、`zero_rad` | 各轴的方向和零位，计算角为 `direction × (原始角度 − zero_rad)` |
| `camera_xyz_m`、`camera_rpy_rad` | 彩色光心相对安装面的三维偏移和光学坐标系姿态，单位分别为米和弧度 |

```bash
ros2 launch rgbd_cube_and_tower_arm cube_and_tower.launch.py \
  source:=external arm_config:="$PWD/src/rgbd_cube_and_tower_arm/config/arm.json"
```

### 窗口能看到目标，为什么矩阵为空？

窗口上方目标表和 `detections` 消息中的 `objects[].distance_m` 显示相机斜距。下方矩阵需要用关节位姿把物体中心变换到底座系，再投影到实测地面。条件不足时发布 **0×3 空矩阵**，可在 `detections` 消息中查看 `stats.matrix_status`。

| 状态 | 检查项 |
| --- | --- |
| `uncalibrated` | 尺寸和外参默认留空，需填齐后重新启动相关节点 |
| `no_pose` | 检查 `/rgbd_cube_and_tower_arm/joint_angles` 和 `/rgbd_cube_and_tower_arm/camera_transform` 是否有消息 |
| `pose_out_of_sync` | 检查两路时间戳及 `stats.pose_delta_ms`，默认最大时间差为 50 ms |
| `frame_mismatch` / `invalid_stamp` | 检查彩色图的坐标系名称与时间戳 |
| `no_ground` | 检查地面是否可见，以及底座高度、连杆长度和相机安装外参是否准确 |
| `no_objects` | 已有有效地面和位姿，本帧没有识别到目标 |

时间与地面筛选阈值见 [cube_and_tower.json](https://github.com/gracilaria-none/rc27-depth-camera/blob/codex/rgbd_cube_and_tower_arm/src/rgbd_cube_and_tower_arm/config/cube_and_tower.json)。完全断流时不会产生新矩阵，下游应检查消息是否超时。

## 验证记录

下表保留各版本的历史验证结果。测试场景与软硬件环境不同，不能直接据此比较性能。

| 版本 | 验证范围 |
| --- | --- |
| 方块与球体 | 117 项测试，做过 D435 实机验证 |
| 单立方体严格版 | 10 项测试，D435 实测红、蓝、混色目标距离分别为 1.30 m、1.84 m、0.73 m |
| 叠放与塔（Jazzy） | 22 项测试，覆盖两层组合、塔色、上下层错位和中心距离 |
| 叠放与塔（Humble） | 构建和模拟输入验证，详见 [22.04 移植说明](https://github.com/gracilaria-none/rc27-depth-camera/blob/rgbd_cube_and_tower_22.04/README.md) |
| RT | 35 项测试通过，包内提供合成相机和离线基准 |
| free | 包内提供有地面、无地面两组离线基准，分别运行 `ros2 run rgbd_cube_and_tower_free benchmark --floor --check` 和 `ros2 run rgbd_cube_and_tower_free benchmark --check` |
| ARM | 70 项测试通过，带窗口的 300 帧模拟流约 30 Hz。关节反馈与底座矩阵已用模拟数据验证，实际机械臂仍需标定和实测 |

## 维护约定

新增版本时，在选型表补齐分支、包名和包内文档链接。发布前用对应分支的启动文件核对命令和默认参数，`main` 保持为文档入口。
