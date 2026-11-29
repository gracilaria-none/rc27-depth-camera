# D435 在 ROS 2 里的消息结构（本机实测）

> 环境：Ubuntu 24.04 + ROS 2 Jazzy + `realsense2_camera` **4.58.4**
> 实测时间：2026-11-13，相机已接在 **USB 3.2（5000 Mbps）** 上
> 复现命令：`./ros2_probe_d435.sh`（原始输出在 `ros2_dumps/`）

---

## 一、话题清单（实测，默认 launch）

`ros2 launch realsense2_camera rs_launch.py pointcloud.enable:=true align_depth.enable:=true`

```
/camera/camera/color/image_raw                      sensor_msgs/msg/Image
/camera/camera/color/camera_info                    sensor_msgs/msg/CameraInfo
/camera/camera/color/metadata                       realsense2_camera_msgs/msg/Metadata
/camera/camera/depth/image_rect_raw                 sensor_msgs/msg/Image
/camera/camera/depth/camera_info                    sensor_msgs/msg/CameraInfo
/camera/camera/depth/metadata                       realsense2_camera_msgs/msg/Metadata
/camera/camera/depth/color/points                   sensor_msgs/msg/PointCloud2
/camera/camera/aligned_depth_to_color/image_raw     sensor_msgs/msg/Image
/camera/camera/aligned_depth_to_color/camera_info   sensor_msgs/msg/CameraInfo
/camera/camera/extrinsics/depth_to_color            realsense2_camera_msgs/msg/Extrinsics
```

- 命名空间 `camera` + 节点名 `camera` → 前缀是 **`/camera/camera/`**（两个 `camera` 不是笔误）
- `aligned_depth_to_color/*` 需要 `align_depth.enable:=true`
- `depth/color/points` 需要 `pointcloud.enable:=true`
- 红外 `infra1/2/image_rect_raw` 默认**不开**（`enable_infra:=true` 才有）
- D435 **没有 IMU**；D435i 才有 `imu` 和 `~/imu/imu_info`

默认档位（来自节点日志 `Open profile`）：

| 流 | 默认 profile |
|---|---|
| Depth | **848×480 @ 30** → 实测硬件 **34 fps** |
| Color | **640×480 @ 30** |

---

## 二、`sensor_msgs/msg/Image`

```
std_msgs/Header header
  builtin_interfaces/Time stamp
    int32  sec
    uint32 nanosec
  string frame_id
uint32 height
uint32 width
string encoding
uint8  is_bigendian
uint32 step            # 每行字节数
uint8[] data           # 长度 = step × height
```

### 实测三路图像

| 话题 | 分辨率 | encoding | step | len(data) |
|---|---|---|---|---|
| `color/image_raw` | 640×480 | `"rgb8"` | 1920 | 921600 |
| `depth/image_rect_raw` | 848×480 | `"16UC1"` | 1696 | 814080 |
| `aligned_depth_to_color/image_raw` | 640×480 | `"16UC1"` | 1280 | 614400 |

`frame_id` 分别是 `camera_color_optical_frame` / `camera_depth_optical_frame`
（对齐深度流用的是**彩色**的光学帧，因为已重投影到彩色视锥）。

⚠️ **深度是 uint16 毫米**：`data` 里 309 = 0.309 m；0 表示无效。
⚠️ `data` 是一维数组，要自己 reshape：

```python
import numpy as np
depth = np.frombuffer(m.data, np.uint16).reshape(m.height, m.width)   # mm
color = np.frombuffer(m.data, np.uint8).reshape(m.height, m.width, 3)  # RGB
```

---

## 三、`sensor_msgs/msg/CameraInfo`

实测值（848×480 深度流）：

```
header.frame_id  : camera_depth_optical_frame
width x height   : 848 x 480
distortion_model : "plumb_bob"
d[]              : [0.0, 0.0, 0.0, 0.0, 0.0]     ← 已整流，畸变为 0
k[]              : fx=428.5505  0  cx=423.5435
                   0  fy=428.5505  cy=234.1363
                   0  0  1
p[]              : fx=428.5505  fy=428.5505  cx=423.5435  cy=234.1363  Tx=0
binning          : 0 x 0
roi              : 0,0 0x0  do_rectify=False
```

要点：

- 话题名是 `image_rect_raw` → 图像**已整流**，所以 `d` 全 0、`distortion_model` 只是占位；
- `p[3]`（Tx）为 0，说明单目内参，不是立体对；
- 这和 `rs_config.txt` 里的 `Fx/Fy/PPX/PPY` 对得上（848×480 档 Fx=428.55）。

---

## 四、`sensor_msgs/msg/PointCloud2`

实测（`depth/color/points`）：

```
header.frame_id : camera_depth_optical_frame
height x width  : 1 x 141112          ← 无序点云，width = 点数
point_step      : 20 字节/点
row_step        : 8140800
is_dense        : True
len(data)       : 2822240             = 141112 × 20
fields:
    x     offset=0    datatype=7 (FLOAT32)  count=1
    y     offset=4    datatype=7 (FLOAT32)  count=1
    z     offset=8    datatype=7 (FLOAT32)  count=1
    rgb   offset=16   datatype=7 (FLOAT32)  count=1
```

**注意两个和网上常见说法不一样的地方**：

1. `point_step` 是 **20**，不是 12/16 —— `x,y,z` 占 0–11，`rgb` 在 offset 16，中间和末尾有填充；
2. 带 `rgb` 字段（因为开了 `pointcloud.enable`，默认带彩色贴图），`rgb` 是 **FLOAT32 位打包**的颜色，不是 uint8。

取点用现成工具，别手算偏移：

```python
from sensor_msgs_py import point_cloud2
pts = point_cloud2.read_points(msg, field_names=("x","y","z"), skip_nans=True)
# 单位是「米」，和深度图的「毫米」不一致！
```

---

## 五、`realsense2_camera_msgs`（实测定义）

### `Metadata`（`color/metadata`、`depth/metadata`）

```
std_msgs/Header header
string json_data
```

`json_data` 是压缩成一行的 JSON，实测内容：

```json
{"frame_number":445,"clock_domain":"hardware_clock","frame_timestamp":1078.751,
 "frame_counter":0,"hw_timestamp":1078751,"sensor..."}
```

其中 `frame_number` 是**硬件帧计数**，可用来算真实帧率（不受 ROS 丢包影响）：

```bash
# 间隔 10 秒读两次 frame_number，差值 / 10 = 硬件 fps
ros2 topic echo /camera/camera/depth/metadata --once | grep -o '"frame_number":[0-9]*'
```

实测：445 → 787，约 **34 fps**（30 fps 档位的正常值）。

### `Extrinsics`（`extrinsics/depth_to_color`）

```
# 注意：没有 header 字段
float64[9] rotation      # 列优先 3x3 旋转矩阵
float64[3] translation   # 平移，单位米
```

实测值：

```
rotation ≈ 单位阵（偏差 < 0.004）
translation ≈ [0.01497, -0.00011, -0.00008] m   ← 深度→彩色 约 15 mm 基线
```

即深度相机与彩色相机光心相距约 1.5 cm，做点云贴色/融合时用这个外参。

### 其它（D435 用不到，D435i 才有）

```
# IMUInfo.msg
std_msgs/Header header
float64[12] data
float64[3]  noise_variances
float64[3]  bias_variances
```

另有个 `RGBD.msg`（header + 两路 CameraInfo + 两路 Image），是给需要严格同步的场景用的紧凑包，默认不发布。

---

## 六、TF 坐标系（实测）

```
camera_link
├── camera_color_frame  → camera_color_optical_frame
├── camera_depth_frame  → camera_depth_optical_frame
├── camera_infra1_frame → camera_infra1_optical_frame
└── camera_infra2_frame → camera_infra2_optical_frame
```

实测 `camera_link → camera_depth_optical_frame`：

```
Translation: [0, 0, 0]
Rotation   : RPY = (-90°, 0°, -90°)
```

`*_frame` 是机械系（Z 前、X 右）；`*_optical_frame` 是光学会（**Z 前、X 右、Y 下**）。
图像消息的 `frame_id` 用的一律是 `*_optical_frame`。

```bash
ros2 run tf2_ros tf2_echo camera_link camera_depth_optical_frame
```

---

## 七、QoS：`ros2 topic echo` 收不到数据的坑

图像/点云走 **SensorDataQoS（best_effort）**，默认 `echo` 是 reliable，订阅不上：

```bash
ros2 topic echo /camera/camera/depth/image_rect_raw \
  --qos-reliability best_effort --once
```

自己写订阅：

```python
from rclpy.qos import qos_profile_sensor_data
node.create_subscription(Image, topic, cb, qos_profile_sensor_data)
```

另外节点启动时有告警：

```
frame's time domain is HARDWARE_CLOCK. Timestamps may reset periodically.
```

因为没有打内核补丁（`librealsense2-dkms` 在 7.0 内核上装不了），时间戳来自相机硬件时钟，
**跨长时间运行会归零**。做多传感器融合时建议用 `header.stamp` 做相对时间，别当 Unix 绝对时间用。

---

## 八、最小可跑订阅示例

```python
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
import numpy as np

class Probe(Node):
    def __init__(self):
        super().__init__('d435_probe')
        self.create_subscription(
            Image, '/camera/camera/depth/image_rect_raw',
            self.cb, qos_profile_sensor_data)
        self.got = False

    def cb(self, m: Image):
        if self.got:
            return
        self.got = True
        d = np.frombuffer(m.data, np.uint16).reshape(m.height, m.width)
        print(f'frame_id={m.frame_id} {m.width}x{m.height} {m.encoding}')
        print(f'中心深度 = {d[m.height // 2, m.width // 2]} mm')

rclpy.init()
rclpy.spin(Probe())
```

---

## 九、调试命令速查

```bash
ros2 topic list -t | grep camera
ros2 topic hz /camera/camera/depth/image_rect_raw      # 注意：Python 端会丢包，偏低
ros2 topic echo /camera/camera/depth/camera_info --once
ros2 topic echo /camera/camera/color/image_raw --qos-reliability best_effort --once --field header
ros2 param list /camera/camera
ros2 node info /camera/camera
ros2 run tf2_ros tf2_echo camera_link camera_depth_optical_frame
```

⚠️ 测帧率**别只用 `ros2 topic hz`**：实测它报 15.9 Hz，而硬件帧计数显示 34 fps。
要准就用上一节的 `frame_number` 差值法。

---

## 十、本次踩过的坑

1. `set -u` + `source /opt/ros/jazzy/setup.bash` 会报 `AMENT_TRACE_SETUP_FILES: unbound variable`
   → source 前后加 `set +u` / `set -u`。
2. `kill $!`（launch 的 PID）**杀不掉子节点**，残留节点会抢设备，表现为
   `xioctl(VIDIOC_S_FMT) failed, errno=5` + 帧率掉到 6 fps。
   正确做法：`pkill -f "[r]ealsense2_camera_node"`（方括号防止匹配到自己的命令行）。
3. `ros2 topic hz` 明显低估帧率，见第九节。
