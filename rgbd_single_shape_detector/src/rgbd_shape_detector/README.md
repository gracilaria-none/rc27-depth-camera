# rgbd_shape_detector

> ROS 2（Jazzy）纯 Python 包：用 **深度图找正方体 / 球体**、用 **RGB 判断红/蓝/红蓝**，
> 并支持按**已知边长**（红/蓝/混色三种）校验识别结果。
> 面向 Intel RealSense D435，相机已在本机实测通过。
>
> 两种检测模式：`color`（先按颜色分割，旧流程）和 `depth`（**先用深度找物体再取色**，
> 面向 ROBOCON 场地本身带红蓝色块的情况）。
>
> ⚠️ **只支持单体摆放的物体，叠放不能识别。** 本包按“一个物体 = 一个独立连通域”
> 识别；两个方块上下叠放时点云会连成同一块，合并后的高度约 0.67–0.72 m，超过
> `max_extent_m=0.6`、也对不上任何配置尺寸，**整摞会被直接过滤掉（两个方块都不报）**。
> 需要逐个识别时请把物体分开摆放，详见 [1.2 节](#12-只支持单体摆放叠放不识别)。

![检测效果](docs/demo.png)

> 合成场景实测：红球 / 蓝球 / 红蓝双色正方体 / 红正方体全部识别正确，
> 标签格式为 `#编号 形状/颜色 距离 置信度`。

真机实测：手持「上红下蓝」纸箱（0.49m）——判为 `cube/mixed`，置信度 0.78，
面片覆盖率 0.99，红色占 68% / 蓝色占 32%：

![真机上的红蓝箱子](docs/real_box.png)

---

## 1. 能识别什么

| 目标 | 判定依据 |
|---|---|
| **形状**：正方体 / 球体 | 深度点云的「球模型 vs 面片模型」残差对比 |
| **颜色**：红 / 蓝 / 红蓝 | 在该物体自己的像素里做 HSV 统计（`depth` 模式）或 HSV 连通域（`color` 模式） |
| **三种正方体** | RGB 红蓝占比 + **已知边长**（红/蓝/混色各一个尺寸，可按 ROBOCON 规则配置） |

输出同时给出：三维位置、可见表面包围盒、距离、**估出的正方体边长**、尺寸判类、
置信度，以及全部判别中间量（平面度、面片覆盖率、球拟合半径/残差、噪声估计……）。

### 1.1 为什么需要「深度优先」（ROBOCON 2026 场景）

第 26 届全国大学生机器人大赛 ROBOCON「女娲补天」（依据 ABU ROBOCON 2027 规则）里：

* 塔基 / 中段：**350 mm × 350 mm × 350 mm** 纸盒，红 `223-34-34` / 蓝 `50-0-255`；
* 塔顶：**200 mm × 200 mm × 200 mm** 纸盒，**4 个侧面半红半蓝、2 个顶面一红一蓝**，
  也就是「一半红一半蓝」的立方体；
* 而场地上的启动/重试区恰好也是 `223-34-34` 红、`50-0-255` 蓝——
  **和方块同一个颜色**（详见规则附录 1 材质规格与颜色）。

所以纯颜色分割会把大片场地当成方块：红方块站在红区上时，颜色连通域会和地面连成一片。
`depth` 模式改成先用深度拟合地面（地面区 / L1 / L2 多层都支持），去掉地面后剩下的
“立起来的点”就是候选物体，再只在这些物体自己的像素里取色。实测对比：

| 深度优先（3 个目标全对） | 纯颜色（只剩 1 个） |
|---|---|
| ![深度优先](docs/robocon_depth.png) | ![纯颜色](docs/robocon_color.png) |

规则出处：[ROBOCON 2026 女娲补天竞技赛规则 V1](https://www.robocon.org.cn/sys-nd/131.html)、
[ABU Robocon 2027 Rulebook](https://www.robocon.org.cn/)。

### 1.2 只支持单体摆放（叠放不识别）

本包分割的前提是**一个物体对应一个独立的深度连通域**：

* **分开摆放**：正常识别。两个同尺寸方块并排、间隙 ≥ 10 cm 时可以分别报出；
* **上下叠放**（塔基 + 中段，或两个同尺寸箱子摞在一起）：两个箱子的点云在图像上
  连成一片，被当成**一个**物体；合并后高度约 0.67–0.72 m，超过 `max_extent_m=0.60`，
  或者边长对不上 0.35/0.20 任何一类，最终**整摞被丢弃**——表现是“一个都不报”，
  而不是报错；
* **垂直间隙实测要 ≥ 10 cm 才会分开**：2–5 cm 的缝会被下层箱子的顶面在图像里
  “填上”，仍然连成一块；
* 如果业务上必须识别叠放（例如判塔），需要另行实现**分层切分**或输出 `stack` 类型，
  当前版本没有做。

> 结论：**本包只用于识别单体摆放的方块/球；叠放场景请先把物体分开，或等后续叠放支持。**

---

## 2. 环境与依赖（本机已全部就绪）

* Ubuntu 24.04 + ROS 2 **Jazzy**
* `realsense2_camera` 4.58.4（驱动已装，相机实测 848×480 深度 / 640×480 彩色）
* Python 依赖：`numpy`、`opencv-python`(系统 cv2 4.6)、`cv_bridge`、`message_filters`、`visualization_msgs`
* 无需 `vision_msgs`，也不需要自定义 msg 包（全部用标准消息 + JSON）

D435 的话题/内参/坑位记录见工作区里的
[`ros2_d435_msg_structure.md`](../../../../ros2_d435_msg_structure.md)。
Ubuntu 22.04（ROS 2 Humble）与 24.04（Jazzy）的差异、包名替换和相机话题适配见
[`ubuntu-2204-vs-2404.md`](../../../../ubuntu-2204-vs-2404.md)。

---

## 3. 构建

```bash
cd ~/Desktop/depth_camera_workspace/rgbd_single_shape_detector   # 当前分支工作区
source /opt/ros/jazzy/setup.bash
colcon build --packages-select rgbd_shape_detector --symlink-install
source install/setup.bash
```

---

## 4. 快速开始

### 4.1 真机一条龙（相机 + 检测）

```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 launch rgbd_shape_detector camera_with_detector.launch.py
# 想同时开 RViz2：
ros2 launch rgbd_shape_detector camera_with_detector.launch.py rviz:=true
```

launch 里已经带上 `align_depth.enable:=true`、`enable_sync:=true`。
**必须用 `aligned_depth_to_color`**（和彩色图逐像素对齐），否则颜色和深度对不上。

> 启动时 realsense 会打印几行黄色 `Warning: Parameter 'xxx' is not supported`，
> 那是它在遍历外层 launch 参数（`rviz`、`detector_config` 等）时给出的提示，
> 不影响运行，参数也不会真的传给相机。

### 4.2 相机已经在别处跑着

```bash
ros2 launch rgbd_shape_detector detector.launch.py
# 话题/阈值不一样：改 JSON（复制一份改两行），再指定它
ros2 launch rgbd_shape_detector detector.launch.py detector_config:=$HOME/my_detector.json
```

话题也在 JSON 里（`color_topic` / `depth_topic` / `camera_info_topic`），
这样就不会出现「launch 默认值把 JSON 覆盖掉」的坑。

### 4.3 手头没有物体？用合成场景

```bash
ros2 launch rgbd_shape_detector demo_sim.launch.py
# 开 RViz、让物体缓慢移动：
ros2 launch rgbd_shape_detector demo_sim.launch.py rviz:=true animate:=true
```

默认场景是：红正方体、蓝球、红蓝双色正方体、红球。
换成自己的场景（JSON）：

```bash
ros2 launch rgbd_shape_detector demo_sim.launch.py 'scene_json:={"objects":[
  {"shape":"cube","color":"mixed","xyz":[-0.06,0.15,0.55],"size":0.06,"rpy":[0,0.5,0]},
  {"shape":"sphere","color":"red","xyz":[0.10,0.155,0.62],"size":0.05}]}'
```

字段：`shape` = `cube|sphere`，`color` = `red|blue|mixed`，`xyz` 相机坐标（米），
`size` 边长/直径，`rpy` 弧度（正方体一般只改第二个数 = 桌面上转的角度）。

### 4.4 没有深度相机时怎么测（仿真，完全不需要硬件）

相机不在手边也能把整条链路跑通：

```bash
# ① 一条命令跑 ROBOCON 场景：红/蓝 350mm 塔基 + 200mm 半红半蓝塔顶 + 200mm 球
ros2 launch rgbd_shape_detector demo_robocon.launch.py            # 加 rviz:=true 看 RViz
# ② 原来的小方块演示场景（5/5/6cm）
ros2 launch rgbd_shape_detector demo_sim.launch.py
# ③ 量化批测：随机场景，输出形状/颜色准确率
ros2 run rgbd_shape_detector benchmark_synthetic --trials 60
# ④ 单元/集成测试（69 个，全部纯 numpy/OpenCV，不需要 ROS 话题）
python3 -m pytest src/rgbd_shape_detector/test -q
```

仿真节点按 `config/robocon_scene.json` 渲染 RGB + 深度，话题和真机完全一样，
检测节点用的是同一份 `detector_config.json`。效果：

![ROBOCON 场景仿真](docs/demo_robocon.png)

`scene_json` 参数既接受 JSON 字符串，也接受 **JSON 文件路径**，
想换场景直接改 [`config/robocon_scene.json`](config/robocon_scene.json) 再跑。
接上相机后把命令换成 `camera_with_detector.launch.py` 即可，其余配置不用动。

### 4.5 看结果

```bash
# 彩色图 + 框 + 标签（在 RViz 的 Image 里看，或 rqt_image_view）
ros2 run rqt_image_view rqt_image_view /rgbd_shape_detector/annotated_image
# 终端里也有每秒一行的摘要：
# 检测到 4 个目标: #0 sphere/red 0.95m 91%; #1 sphere/blue 0.60m 94%; ...
```

### 4.6 自测 / 现场评估算法

```bash
# 100 个随机合成场景，输出形状/颜色准确率、混淆矩阵、失败样本的特征值
ros2 run rgbd_shape_detector benchmark_synthetic --trials 100
# 保存可视化到目录里逐张看
ros2 run rgbd_shape_detector benchmark_synthetic --trials 30 --save-dir /tmp/bench
# 更差的深度噪声下测鲁棒性
ros2 run rgbd_shape_detector benchmark_synthetic --trials 100 --noise-std-mm 4
# 对比两种检测模式（默认 depth，与部署配置一致）
ros2 run rgbd_shape_detector benchmark_synthetic --trials 60 --mode color
```

### 4.7 可视化界面（只读监控）

![可视化界面](docs/dashboard.png)

> 截图在负载较高的虚拟机上采集，帧率偏低；实际机器人上标注图/深度均为 10 Hz。

一个 PyQt5 窗口：左边**上下两栏**分别是标注图和深度伪彩色图（近=暖色、远=冷色，无效点黑
色），右边是检测摘要、目标表格和 N×3 物体矩阵，底部状态栏显示**彩色 / 深度 / 检测 / 矩阵**
四路频率与累计帧数。只订阅、不发布，也不改检测参数。

深度图默认取 JSON 里的 `depth_topic`（和检测节点用的同一路对齐深度）；也可以单独指定：

```bash
ros2 run rgbd_shape_detector dashboard --ros-args -p depth_topic:=/camera/camera/aligned_depth_to_color/image_raw
ros2 run rgbd_shape_detector dashboard --ros-args -p depth_min_m:=0.1 -p depth_max_m:=1.5   # 改伪彩色范围
```

```bash
# 单独打开窗口（检测节点已在运行时）
ros2 launch rgbd_shape_detector dashboard.launch.py

# 没有相机：同时启动 ROBOCON 仿真 + 检测 + 窗口（一条命令）
ros2 launch rgbd_shape_detector dashboard.launch.py demo:=true

# 真机：camera_with_detector.launch.py 默认就会带窗口，不需要时：
ros2 launch rgbd_shape_detector camera_with_detector.launch.py dashboard:=false

# 直接跑节点 / 换话题
ros2 run rgbd_shape_detector dashboard
ros2 run rgbd_shape_detector dashboard --ros-args -p annotated_topic:=/other/image
```

**开关在 JSON 里**：`detector_config.json` 的 `"enable_dashboard": true`。

- `true`（默认）：启动界面节点时创建窗口；
- `false`：界面节点打一条日志后直接退出（返回 0），不创建窗口——机器人上没有显示器时设成
  `false` 即可；
- 临时覆盖：`ros2 run rgbd_shape_detector dashboard --ros-args -p enable_dashboard:=false`。

窗口是纯订阅端，关掉它不影响检测；Ctrl+C 或直接关窗口都会正常退出，不残留进程。

---

## 5. 话题接口

| 方向 | 话题 | 类型 | 说明 |
|---|---|---|---|
| 订阅 | `/camera/camera/color/image_raw` | `sensor_msgs/Image` | rgb8 |
| 订阅 | `/camera/camera/aligned_depth_to_color/image_raw` | `sensor_msgs/Image` | 16UC1 毫米，必须与彩色同分辨率 |
| 订阅 | `/camera/camera/color/camera_info` | `sensor_msgs/CameraInfo` | 内参 |
| 发布 | `/rgbd_shape_detector/detections` | `std_msgs/String` | JSON，见下 |
| 发布 | `/rgbd_shape_detector/object_matrix` | `std_msgs/Float64MultiArray` | **N×3 物体矩阵**，见 5.1 |
| 发布 | `/rgbd_shape_detector/annotated_image` | `sensor_msgs/Image` | bgr8，画了框/轮廓/标签 |
| 发布 | `/rgbd_shape_detector/markers` | `visualization_msgs/MarkerArray` | RViz 三维标记 |
| 发布 | `/rgbd_shape_detector/debug/color_mask` | `sensor_msgs/Image` | mono8，默认关闭 |

### 5.1 物体矩阵 `~/object_matrix`

给控制程序用的紧凑数据：``Float64MultiArray``，`layout` 就是矩阵大小，
`data` 是 N×3 矩阵（行优先），**按距离由近到远排序**：

| 列 | 含义 | 单位 |
|---|---|---|
| 0 | 物体类型码 | 见下表 |
| 1 | 距离（相机到物体） | 米 |
| 2 | 相对**右侧面正方向**的水平夹角 | 弧度（`angle_in_degrees: true` 时是度） |

类型码：

| 码 | 物体 | 码 | 物体 |
|---|---|---|---|
| 0 | 未知 | 5 | 蓝球 |
| 1 | 红正方体 | 6 | 混色球 |
| 2 | 蓝正方体 | 7 | 正方体（颜色未知） |
| 3 | 混色正方体 | 8 | 球（颜色未知） |
| 4 | 红球 | | |

角度定义（在机器人水平面内，0° = 右侧面正方向，即相机 +X；正值朝前）：

| 物体在 | 角度 |
|---|---|
| 正右（贴着右侧面） | 0° |
| 右前 45° | +45° |
| 正前 | +90° |
| 右后 45° | −45° |
| 正后 | ±180° |
| 正左 | −90° |

水平面用深度模式拟合出的支撑面法向来定（相机俯仰不影响结果）；
`angle_reference_deg` 可以把 0° 绕竖直轴再转一个角度（相机装歪、或右侧面法线与
相机 +X 不一致时用）。

真机/仿真实测输出（4 个目标，最近的混色正方体排第一行）：

```
layout.dim = [{label: objects, size: 4, stride: 3}, {label: features, size: 3, stride: 1}]
data = [3.0, 1.503, 1.574,     # 混色正方体 1.50m +90.2°
        1.0, 1.951, 1.836,     # 红正方体   1.95m +105.2°
        2.0, 2.233, 1.360,     # 蓝正方体   2.23m  +77.9°
        4.0, 2.532, 1.194]     # 红球       2.53m  +68.4°
```

订阅端取值：

```python
import numpy as np
from std_msgs.msg import Float64MultiArray

def on_matrix(msg: Float64MultiArray):
    rows, cols = [d.size for d in msg.layout.dim]        # 矩阵大小
    matrix = np.asarray(msg.data, dtype=float).reshape(rows, cols)
    for type_code, distance, angle in matrix:            # 已按距离由近到远
        ...                                              # angle: 弧度（可配置成度）
```

> 注意：`Float64MultiArray` 没有 header（没有时间戳）。需要严格时间同步时，
> 用同一帧的 `~/detections`（带 stamp），或订阅 `~/annotated_image` 的 header。

`detections` 的 JSON（真实输出，已省略重复字段）：

```json
{
  "stamp": {"sec": 1794572918, "nanosec": 427000000},
  "frame_id": "camera_color_optical_frame",
  "image": {"width": 640, "height": 480},
  "intrinsics": {"fx": 608.45, "fy": 607.5, "cx": 316.81, "cy": 242.29},
  "counts": {"total": 4, "cube": 2, "sphere": 2, "red": 1, "blue": 1, "mixed": 1},
  "objects": [
    {
      "id": 2,
      "shape": "cube",              // cube | sphere | unknown
      "color": "mixed",             // red | blue | mixed | unknown
      "confidence": 0.61,
      "bbox": [412, 342, 71, 66],   // x, y, w, h（像素）
      "area_px": 4130,
      "centroid_px": [446.9, 373.6],
      "centroid": [0.144, 0.146, 0.678],   // 可见表面中位点（米，相机系）
      "distance_m": 0.708,
      "extent": [0.085, 0.063, 0.087],     // 可见表面包围盒尺寸（米）
      "red_ratio": 0.209, "blue_ratio": 0.791,
      "merged_parts": 1,
      "cube_size_m": 0.201,          // 由主面片最小外接矩形估出的边长
      "size_class": "mixed",         // 按尺寸判出的类（红蓝同尺寸时为 unknown）
      "size_error": 0.005,           // 与最近一类的相对误差
      "size_matches": ["mixed"],     // 落在容差内的类
      "shape_debug": {
        "shape": "cube", "confidence": 0.80, "reason": "multifacet",
        "scores": {"radius_scale": 0.79, "thickness_ratio": 1.02,
                   "facet_residual": 0.0032, "sphere_facet_ratio": 0.93},
        "plane": {"normal": [-0.571, -0.057, -0.819], "rms": 0.0016,
                  "global_rms": 0.0131, "inlier_ratio": 0.689},
        "sphere": {"valid": true, "center": [0.146, 0.150, 0.693],
                   "radius": 0.0338, "rms": 0.0030, "inlier_ratio": 0.588},
        "features": {"n_points": 4085, "noise_sigma": 0.0018,
                     "plane_threshold": 0.0045, "facet_count": 2,
                     "facet_coverage": 0.929, "facet_p90": 0.0032,
                     "sphere_rms": 0.0030, "sphere_inlier_ratio": 0.588,
                     "normal_concentration": 0.0, "pca_planarity": 0.372,
                     "depth_span": 0.087, "width": 0.085,
                     "height": 0.063, "thickness": 0.087}
      }
    }
  ]
}
```

坐标一律是相机光学坐标系（X 右、Y 下、Z 前，单位米）；
`centroid` / `extent` 描述的是**可见表面**，球体要拿 `shape_debug.sphere.center/radius`。

---

## 6. 参数：全部走一个 JSON 文件

**所有参数都写在 [`config/detector_config.json`](config/detector_config.json) 里**，
节点启动时读取它（76 个参数，每个都带中文注释键）。

```bash
# 用包内默认配置（launch 默认就是这样）
ros2 launch rgbd_shape_detector camera_with_detector.launch.py

# 用自己的一份 JSON（拷贝一份改几项即可）
cp src/rgbd_shape_detector/config/detector_config.json ~/my_detector.json
ros2 launch rgbd_shape_detector camera_with_detector.launch.py \
  detector_config:=$HOME/my_detector.json

# 直接跑节点时，用 config_file 参数指定
ros2 run rgbd_shape_detector detector_node --ros-args \
  -p config_file:=$HOME/my_detector.json
```

### 6.1 JSON 怎么写

* 键名 = 参数名，**只写想改的项也行**，没写的用默认值；
* 以 `_` 开头的键是注释（JSON 不支持注释，用这个代替），会被忽略；
* 类型按默认值自动转换（`hsv_sat_min: 111.0` 也当 111 用）；
* **拼错的键直接报错**并列出所有可用参数名，不会静默失效；
* 取值会校验（色相 0~180、比例 0~1、`depth_min < depth_max` 等），一次列出全部问题。

```json
{
  "_说明": "只改三项",
  "hsv_sat_min": 110,
  "max_extent_m": 0.15,
  "processing_rate_hz": 5.0
}
```

### 6.2 参数优先级

```
ROS 参数覆盖（-p / --params-file / launch 传的字典）  >  JSON 文件  >  代码默认值
```

所以 `ros2 run ... -p hsv_sat_min:=120` 仍然能临时盖掉 JSON，方便调试。
节点启动时会打印实际用的配置来源和哪些参数被 ROS 覆盖了，方便排查
「改了 JSON 却没生效」。

`config_file` 留空时，节点自动去包的 `share/.../config/detector_config.json` 找；
就算直接用 `ros2 run` 也会读这份文件，行为与 launch 一致。

### 6.3 常用参数

| 参数 | 部署配置默认 | 作用 |
|---|---|---|
| `detection_mode` | `depth` | `depth`=先用深度找物体再取色；`color`=旧的先按颜色分割 |
| `red_cube_size_m` / `blue_cube_size_m` / `mixed_cube_size_m` | 0.35 / 0.35 / 0.20 | 三种正方体边长（米），0=不启用 |
| `cube_size_tolerance` | 0.25 | 边长相对误差容差（±25%） |
| `cube_require_size_match` | true | 正方体边长对不上任何一类时丢弃 |
| `support_plane_max_count` | 4 | 最多拟合几层支撑面（地面区/L1/L2） |
| `support_plane_threshold_m` | 0.02 | 支撑面内点厚度 |
| `support_plane_min_ratio` | 0.05 | 支撑面至少占有效点比例 |
| `support_plane_min_extent_m` | 0.8 | 支撑面最小跨度（排除方块顶面） |
| `support_plane_parallel_deg` | 12 | 后续支撑面与基准面的平行容差 |
| `support_plane_max_tilt_deg` | 70 | 基准面法向与相机 -Y 的最大夹角（相机可俯仰） |
| `object_min_height_m` / `object_max_height_m` | 0.03 / 1.0 | 高于支撑面多少算物体、多高不算 |
| `depth_morph_kernel` | 3 | 物体掩膜闭运算核（保住立方体顶面/侧面接缝） |
| `color_sample_erode_px` | 4 | 取色前掩膜内缩像素，避开边缘混色 |
| `color_topic` / `depth_topic` / `camera_info_topic` | /camera/camera/... | 输入话题 |
| `processing_rate_hz` | 10.0 | 处理频率，30Hz 输入也不会跑满 CPU |
| `min_area_px` | 150 | 小于该像素面积不算目标 |
| `max_extent_m` | 0.60 | 三维尺寸超过 60cm 的区域不当作目标（过滤彩色墙面） |
| `depth_min_m` / `depth_max_m` | 0.05 / 3.0 | 有效深度范围 |
| `red_hue_ranges` | `[0,12,165,180]` | 红色在色环两端，所以两段 |
| `blue_hue_ranges` | `[95,135]` | 蓝色色相区间 |
| `hsv_sat_min` / `hsv_val_min` | 90 / 40 | 饱和度/亮度下限（暗场景调低 V，白墙调高 S） |
| `mixed_ratio_min` | 0.10 | 红蓝各占 ≥10% 判为双色 |
| `mixed_max_aspect` | 1.8 | 红蓝区域整体太狭长就不算单个双色物体 |
| `merge_gap_px` | 12 | 红蓝两块包围盒间隙 ≤ 该值才合并 |
| `merge_require_same_shape` | true | 只合并同形状（立方+立方 / 球+球） |
| `split_jump_m` | 0.02 | 相邻像素三维距离超过它就不许连通（分前景/背景，报告 L-001） |
| `plane_region_margin_m` | 0.15 | 每层支撑面有效区域外扩（多层平台不串层，报告 L-005） |
| `cube_size_aspect_max` | 1.5 | 主面片投影矩形的长宽比上限（不是正方形面就不当立方体，L-002） |
| `min_color_fraction` | 0.15 | 彩色像素占候选总像素下限，低于则颜色 unknown（L-004） |
| `min_confidence` | 0.20 | 低于该置信度的候选不发布（过滤局部背景碎片） |
| `facet_coverage_cube` | 0.85 | 面片覆盖率阈值；`multifacet` 还要求 ≥2 个**不同朝向**的面片（允许 0.10 余量） |
| `sphere_facet_ratio_max` | 0.50 | 球的残差 / 面片残差 上限（关键判据） |
| `sphere_min_points` | 400 | 球拟合最少点数（几十个点的背景小块会拟合出 3~5cm 假球） |
| `radius_scale_min/max` | 0.75 / 1.40 | 拟合半径 / 视在半径 |
| `adaptive_thresholds` | true | 按实测噪声自动缩放平面/球阈值（`noise_threshold_scale`=2.5，阈值限幅见 `plane_threshold_min/max_m`） |
| `ransac_iterations` | 120 | 性能与稳定性折中 |
| `publish_object_matrix` | true | 发布 `~/object_matrix` 矩阵话题 |
| `angle_reference_deg` | 0.0 | 矩阵角度基准（0 = 相机 +X / 右侧面正方向），单位度 |
| `angle_in_degrees` | false | 矩阵角度用度而不是弧度 |
| `annotate_text_chinese` | false | 标签用中文（需要 OpenCV 带 freetype） |

---

## 7. 算法说明

### 7.1 颜色：先分色，再连通域

1. `BGR→HSV`，红用两段色相 `[0,12]∪[165,180]`，蓝用 `[95,135]`，加 S/V 下限；
2. 开运算去噪点，**闭运算**把同一物体上的小洞补上（也会把紧贴的红蓝两半连成一块）；
3. `connectedComponents` 得到候选目标；
4. 对每个连通域统计红蓝像素占比：
   `red_ratio ≥ 0.10 且 blue_ratio ≥ 0.10 → mixed`，否则取占比大的颜色。

红蓝两半中间有缝（阴影、反光带）时，闭运算连不起来，还有第二条路：
**包围盒相邻 + 深度相近 + 形状相同** 的红块蓝块会被合并成一个目标，`merged_parts=2`。
两块拼起来的整体长宽比超过 `mixed_max_aspect` 时不合并
（红蓝两个独立物体挨在一起时不会被误判成一个双色正方体）。

### 7.2 形状：球模型 vs 面片模型（关键）

单看「像不像平面」或「像不像球」都不够稳，因为
**一个 5cm 正方体也能被一个半径 3cm 的球在 6mm 阈值下覆盖 80% 的点**。
所以本包用的是**同一个点云上两个模型的残差对比**：

```
facet_p90        = 所有点到「最近面片」距离的 90 分位   （正方体模型残差）
sphere_rms       = 球拟合内点的 RMS                      （球模型残差）
sphere_facet_ratio = sphere_rms / facet_p90
```

实测（本机合成数据，2mm 深度噪声）：

| 真值 | sphere_facet_ratio | facet_coverage | radius_scale | sphere_rms |
|---|---|---|---|---|
| **球体** | 0.17 ~ 0.45（中位 0.29） | 0.79 ~ 0.95 | 0.94 ~ 1.01 | 1.0 ~ 1.6 mm |
| **正方体** | 0.36 ~ 2.06（中位 1.31） | 0.88 ~ 1.00 | 0.64 ~ 1.13 | 3.0 ~ 3.4 mm |

判别顺序：

1. **球**：半径落在 [8mm, 30cm] 且 `radius_scale ∈ [0.75, 1.40]`、
   球残差 ≤ 8mm、内点率 ≥ 0.80、且 `sphere_facet_ratio ≤ 0.50`
   （球模型显著优于面片模型）→ `sphere`；
2. **正方体**：面片模型覆盖率 ≥ 0.85（2~3 个平面片覆盖绝大多数点），
   或「主平面很平 + 厚度占比小」→ `cube`；
3. 都不满足：按平面度/法向投票兜底，仍不确定就输出 `unknown`（不硬猜）。

**自适应阈值**：先从局部二阶差分（拉普拉斯）估计深度噪声
`sigma = median(|lap|)/0.6745/√6`，平面内点阈值取 `2.5σ`（限幅 2.5~12mm）。
这样噪声变大（物体远、光照差）时阈值跟着放松，实测 4mm 噪声下形状准确率
从 69% 提升到 97%。

### 7.3 深度优先模式（`detection_mode: "depth"`）

1. **拟合支撑面**：点云上迭代 RANSAC 提平面；第一张必须是“法向接近相机 -Y 且跨度
   ≥0.8m”的大平面（地面区），后续面必须与它平行（L1、L2）。每张面的内点必须来自
   **同一块连续区域**，否则“两个方块顶面连成的假平面”会被误当地面；
   墙、台阶侧面、方块顶面都会被剔除而不当支撑面。
2. **按高度筛物体**：每个点算它到“下方最近支撑面”的高度
   （`h ≥ object_min_height` 且 `h ≤ object_max_height`）；地面、平台上的地面点被去掉，
   方块的顶面/侧面保留。每层支撑面用**自己的法向**算高度，并且只在自己的内点范围
   （外扩 `plane_region_margin_m`）内生效——倾斜平台和“平台外同高度点”都不会再算错。
3. **几何分割 = 高度二值化 + 二维像素连通**（不是按三维间隔聚类）：
   物体掩膜先做 3×3 **闭运算**（用开运算会把立方体顶面和侧面之间 1px 的接缝切掉，
   导致一个方块裂成两块），再按**深度跳变**切断：相邻像素深度差超过
   `split_depth_jump_m`（默认 20mm）就不允许连在一起，防止闭运算把前景和更远的背景
   桥接成一个大连通域（实测真机中央红方块会被并进 2m 大的背景块里）。
   切断之后再取 8 连通域。
4. **形状判别**：沿用 7.2 的球/面片模型对比；`multifacet` 要求**至少 2 个不同朝向**
   的面片（同一个面被切成几片不算），单个平面（覆盖率再高）走 `flat_facet` 路径。
   形状给不出结论时还有**尺寸兜底**：已知颜色 + 正方形面（`cube_size_aspect_max`）
   + 边长命中某一类 → 判立方体，置信度 0.55，JSON 里 `reason="size_rescue"`
   （报告 L-002：分割出的真实方块常落在 unknown，靠边长救回来）。
5. **边长估计**：把点云投影到主面片平面上，取**最小外接矩形**的边长——
   方块转过角度时普通 AABB 会偏大（最多 √2 倍），最小外接矩形不会。
   同时看矩形**长宽比**：超过 `cube_size_aspect_max`（默认 1.8）说明看到的是长条面
   （桌面碎片、墙），不当作立方体。
6. **尺寸判类 + RGB 上色（几何优先）**：边长和三种配置尺寸比对（红/蓝同尺寸时判不出，
   交给 RGB）；尺寸**唯一**匹配某一类时，以这个几何类别作为最终颜色
   （例：200mm 方块就是 ROBOCON 半红半蓝的塔顶，即使只看到红色一面），
   JSON 里会标 `color_conflict` / `color_source: "size"`。
   在物体掩膜（内缩 4px 避开边缘混色）里统计红蓝占比 → `red/blue/mixed`；
   占比以**候选总像素**为分母，彩色占比低于 `min_color_fraction`（默认 0.15）时
   记为 `unknown`，避免几个杂色像素被当成纯色。低于 `min_confidence` 的候选不发布。
   场地颜色全程不参与“找目标”，只参与“上色”。

`demo_sim.launch.py` 默认用 [`config/detector_config_demo.json`](config/detector_config_demo.json)
（部分配置：深度优先 + 5/5/6cm 演示方块），真机用 [`config/detector_config.json`](config/detector_config.json)
（ROBOCON 尺寸 0.35/0.35/0.20）。`benchmark_synthetic --mode depth|color` 可以对比两种模式。

### 7.4 为什么不用深度学习

这个任务几何信息非常明确（平面 vs 球面），用可解释的几何方法：
不需要训练数据、不挑物体纹理、CPU 上就能跑、每个判据都能在 JSON 里看到，
现场换个物体也只需要调几个阈值。

---

## 8. 现场调参指南

先看 `~/detections` 里的 `shape_debug`：

| 现象 | 看哪个量 | 怎么调 |
|---|---|---|
| 根本检测不到 | `annotated_image` / `debug/color_mask` | 物体的 S 太低 → 降 `hsv_sat_min`；太暗 → 降 `hsv_val_min`；太小 → 降 `min_area_px`；色相不对 → 改 `red/blue_hue_ranges` |
| 球被判成正方体 | `facet_coverage` 接近 0.85、`sphere_facet_ratio` 偏大 | 物体太小/太远（噪声大）→ 靠近或换大球；也可微调 `sphere_facet_ratio_max` 到 0.55 |
| 正方体被判成球 | `sphere_facet_ratio` < 0.5、`facet_coverage` 低 | 提高 `facet_min_inlier_ratio`，或降 `facet_coverage_cube` 到 0.80 |
| 双色正方体只报一种颜色 | `red_ratio`/`blue_ratio` | 视角问题（另一半几乎看不见）；换角度或降 `mixed_ratio_min` |
| 两个物体粘成一个 | `merged_parts`、bbox 长宽比 | 调小 `merge_gap_px`，或调小 `mixed_max_aspect` |
| 背景墙面/海报被当目标 | `max_extent_m`、`max_objects` | 调小 `max_extent_m`（比如 0.3），或缩小 `depth_max_m` |
| CPU 吃紧 | `processing_rate_hz` | 降到 5Hz；或减 `ransac_iterations` 到 100 |

---

## 9. 性能（本机 i7，Python 3.12）

| 场景 | 单帧耗时 |
|---|---|
| 640×480，1 个目标 | ~26 ms |
| 640×480，4 个目标（合成场景） | ~76 ms |
| 真实杂乱场景，3 个上千像素的大色块 | ~125 ms |
| 深度优先，3 个 ROBOCON 大方块（约 100px/个） | ~110 ms |

默认 10Hz 处理，30Hz 输入只取其中 1/3。
耗时和「目标像素面积」基本成正比：小物体（几十像素）一个几毫秒，
上千像素的大色块才会到几十毫秒。真实场景里如果大色块多，节点实际处理频率
会降到 5Hz 左右（截图上 `5.0 Hz / 125 ms` 就是这种情况），
想更快就 `processing_rate_hz:=5`、`ransac_iterations:=100`。
深度优先模式每帧还要多拟合支撑平面（约 25ms），大目标多时建议在机器人上把
`processing_rate_hz` 设成 5，效果上 5Hz 足够（方块不会瞬移）。

---

## 10. 已验证

```bash
python3 -m pytest src/rgbd_shape_detector/test -q     # 113 passed
ros2 run rgbd_shape_detector benchmark_synthetic --trials 100
```

* 合成批测（60 场景，2mm 深度噪声）：`--mode depth` **形状 100%、颜色 97.8%**；
  `--mode color` 形状 100%、颜色 98.9%；颜色错的那几例都是
  「双色正方体某一半几乎看不见」的物理退化情况；
* 深度优先专项测试：ROBOCON 尺寸（0.35/0.35/0.20）方块，场地涂上 `223-34-34` 红和
  `50-0-255` 蓝后，`depth` 模式仍只报 3 个方块且颜色/尺寸全对；同一画面 `color`
  模式只剩 1 个（红蓝方块分别被同色场地“吞掉”）；
* 4mm 噪声 + 3% 丢点（color 模式）：形状 99.3%、颜色 98.6%（自适应阈值起效）；
* 真机（D435，640×480 + 848×480 对齐深度）：`camera_with_detector.launch.py`
  端到端跑通，内参自动读取，10Hz 稳定输出；
* JSON 配置：单元测试覆盖「完整性 / 只改部分 / 注释键 / 未知键报错 / 类型转换 /
  取值越界」；节点级测试验证 JSON 值真的生效、配置错误时返回码 2 且无 traceback；
* 无实物仿真 `demo_sim.launch.py`：4 个目标全部判对（红球/蓝球/双色立方/红立方）。

### 已知限制

1. **同一颜色的两个物体挨在一起时会被合并**成一个连通域——这是颜色分割的固有特性，
   把物体分开摆即可。
2. 双色正方体需要**同时看到红蓝两半**；只看得到一面的角度下无法区分，会输出单色。
3. 强反光、彩色背景、彩色灯光会影响颜色阈值，建议物体放在中性色背景上。
4. 形状判据依赖深度质量：物体在画面里建议 **≥ 25~30 像素**（5cm 物体约 0.4~1.2m 内）。
5. 深度图必须与彩色图**同分辨率且已对齐**；否则节点会打错误日志并跳过该帧。
6. `depth` 模式要求**视野里能看到支撑面**（地面区/L1），且相机大致朝上安装
   （`support_plane_max_tilt_deg`，默认 70°）；看不到地面时会跳过本帧并打警告。
7. **只支持单体摆放**：叠在一起的方块（塔基+中段）点云会合并成一块，合并后超过
   `max_extent_m` 或边长对不上任何一类，**整摞被过滤、两个都不报**；详见
   [1.2 节](#12-只支持单体摆放叠放不识别)。物体紧贴（间隙 < 10 cm）同样会合成一个，
   建议留缝。

---

## 11. 目录结构

```
src/rgbd_shape_detector/
├── package.xml / setup.py / setup.cfg
├── config/detector_config.json       # 全部参数（JSON，带注释键；ROBOCON 默认值）
├── config/detector_config_demo.json  # 演示用部分配置（深度优先 + 小方块尺寸）
├── launch/
│   ├── camera_with_detector.launch.py  # 相机 + 检测
│   ├── detector.launch.py              # 只启动检测
│   └── demo_sim.launch.py              # 无实物仿真演示
├── rviz/detector.rviz
├── resource/
└── rgbd_shape_detector/
    ├── detection.py            # Detection/ShapeResult 等数据结构 + JSON 序列化
    ├── config_loader.py        # JSON 配置加载 / 类型转换 / 取值校验
    ├── depth_first.py          # 深度优先：支撑面拟合、高度筛点、尺寸判类
    ├── object_matrix.py        # N×3 物体矩阵（类型码/距离/角度），按距离排序
    ├── geometry.py             # 内参、深度图→点云、16UC1/32FC1 解码
    ├── color_segmenter.py      # HSV 红蓝分割、红蓝占比
    ├── shape_classifier.py     # 平面/面片/球拟合 + 判别（核心）
    ├── detector_core.py        # 完整流程：分割→连通域→深度窗→形状→双色合并
    ├── annotator.py            # 画框/轮廓/标签
    ├── markers.py              # RViz MarkerArray
    ├── detector_node.py        # ROS 2 节点
    ├── render.py               # 合成 RGB-D 渲染器（纯 numpy）
    ├── scene_simulator.py      # 仿真节点
    └── benchmark_synthetic.py  # 合成场景批测
```
