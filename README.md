# Intel RealSense D435 驱动安装与使用（Ubuntu 24.04）

> 相机现已接在 **USB 3.2（5000 Mbps）**，深度 848×480@30 实测 34 fps；
> ROS 2 Jazzy + `realsense2_camera` 4.58.4 也已装好，消息结构见 `ros2_d435_msg_structure.md`。

---

## 本分支

本分支 **`rgbd_single_shape_detector`** 是完整工作区：D435 安装/诊断文档、脚本和实测数据
在根目录，ROS 2 包在 `src/rgbd_shape_detector/`，检查报告在
`src/rgbd_shape_detector/reports/program-check/`。编译、运行都在分支根目录进行。
`main` 分支只放分支目录（说明每个分支实现了什么），不放代码。

---

## 一、当前诊断结果（实测，2026-11-13）

| 项目 | 状态 | 说明 |
|---|---|---|
| Ubuntu 版本 | 24.04.5 (noble) | 内核 `7.0.0-31-generic` |
| USB 识别 | ✅ | `8086:0b07 Intel Corp. RealSense D435`，VID/PID 正确 |
| UVC 驱动 | ✅ | `uvcvideo` 已加载并注册了 `video0`–`video5` 6 个节点 |
| librealsense2 | ✅ 2.59.1 | `rs-enumerate-devices` / `realsense-viewer` 可用 |
| udev 规则 | ✅ | `/dev/video0-5` 为 `crw-rw-rw- root:plugdev` |
| 用户组 | ✅ | `gracilaria` 已加入 `video`、`plugdev` |
| 设备枚举 | ✅ | D435，序列号 `317222073653`，固件 `5.17.3.10` |
| **实测取帧** | ✅ | 深度流稳定输出，中心测距 **0.309 m** |
| **USB 链路** | ✅ **5000 Mbps（USB 3.2）** | 直连 4-2 口，已从 USB2 换过来 |
| ROS 2 | ✅ Jazzy | `realsense2_camera` 4.58.4，实测话题结构见 `ros2_d435_msg_structure.md` |

### 1.1 USB 链路（问题已解决）

**现状：USB 3.2，5000 Mbps，直连 4-2 口。** 深度 848×480@30 实测硬件 **34 fps**，无报错。

最初排查时它接在 USB 2.0 上（经 Genesys Hub），当时的链路：

```
Bus 003 (480M, USB2.0 根控制器)
  └─ 3-3  Genesys Logic USB2.0 Hub
       └─ 3-3.1  Intel RealSense D435   speed=480Mbps  version=2.10
Bus 002 (20000M, USB3.0 根控制器)  ← 当时空着没用
```

换到 USB3 口后可用档位对比（`rs_config.txt` 的 Supported modes）：

| 流 | USB 2.0 时 | USB 3.2 现在 |
|---|---|---|
| 深度 | 640×480@30、848×480@10、1280×720@**6** | 848×480@**30**、1280×720@30、480×270@90 |
| 彩色 | 640×480@30、1280×720@15、1920×1080@8 | 1920×1080@**30** |

> 判断链路看 `speed`，别看看序列号：USB2 下 USB 描述符的序列号字段为空，
> 但 librealsense 仍能从 ASIC 读到 `317222073653`。

### 1.2 能看到多大范围（读自本机内参，`rs_config.txt`）

| 传感器 | 视场角 H×V（本机实测） | 官方标称 |
|---|---|---|
| 深度 / 红外 | **89.4° × 58.2°** | 87° × 58°（±3°） |
| 彩色 RGB | **70.1° × 43.1°** | 69.4° × 42.5° |

不同距离下画面覆盖的实体范围（深度流）：

| 距离 | 宽度 | 高度 |
|---|---|---|
| 0.3 m | 0.59 m | 0.33 m |
| 0.5 m | 0.99 m | 0.56 m |
| 1.0 m | 1.98 m | 1.11 m |
| 2.0 m | 3.96 m | 2.23 m |
| 3.0 m | 5.94 m | 3.34 m |

彩色视场比深度窄（约 70%），所以**彩色画面比深度画面“小一圈”**，做对齐时以彩色为准会裁掉两侧。

量程：

- **理想工作范围 0.3–3 m**，此区间精度最好；
- **近端盲区约 0.2–0.3 m**，再近基本测不到（深度图大片黑）；
- 3 m 以外仍能出数，但误差迅速增大（双目测距误差约与距离平方成正比）；**最远约 10 m**，强烈依赖场景纹理与光照；
- 室外强光下红外投射器被阳光淹没，**白天户外基本不可用**；
- 玻璃、镜面、纯黑吸光材质测不到。

> 之前实测的 0.309 m 正好贴着近端下限，这也解释了那张深度图里为什么有大片黑色（超出量程或缺乏纹理的区域）。

**处理**：换笔记本/主板上的 **USB 3.0 蓝色接口**，用相机原装的那根 USB 3 数据线，**不要经过 USB Hub / 扩展坞**。换好后跑：

```bash
./check_d435.sh
```

第 2 项显示 `5000 Mbps` 就对了。

---

## 二、安装驱动（在你自己的终端里执行）

> ⚠️ 我当前运行在受限沙箱中（无 `sudo`、`/dev` 被隔离），无法直接把包装到系统里。
> 下面脚本是给你在本机终端执行的，一条命令即可。

```bash
cd ~/Desktop/depth_camera_workspace
chmod +x install_realsense.sh check_d435.sh

# 默认安装：SDK + udev 规则 + video 组权限（推荐）
sudo ./install_realsense.sh
```

脚本做的事：

1. 安装基础依赖（`curl`、`libusb-1.0-0`、`v4l-utils`、`rsync`、`at`）
2. 写入**正确的签名公钥**（`FB0B24895113F120`）并添加 Intel apt 源 —— 该源提供 noble/24.04 包，最新 `2.59.1`
3. 安装 `librealsense2` + `librealsense2-utils`（含 `realsense-viewer`、`rs-enumerate-devices`）
   + `librealsense2-dev`（C++ 头文件）+ `librealsense2-udev-rules`
4. 刷新 udev、把当前用户加入 `video` 组
5. 自动枚举一次设备

### 2.1 关于 `librealsense2-dkms`（内核补丁）——默认不装

```bash
sudo ./install_realsense.sh --with-dkms   # 需要时再装
```

- 它会给 `uvcvideo` 打补丁，换取 **硬件时间戳 / HDR / 多机同步** 等高级特性；
- 但补丁只跟到 6.x 内核，你这台是 **7.0.0-31**，**大概率编译失败**；
- **不装完全不影响 D435 出深度图/彩色图/红外图**，官方 SDK 会正常走标准 UVC 路径。

### 2.2 手动安装（等价步骤，保险起见留档）

```bash
sudo apt update
sudo apt install -y curl gnupg lsb-release v4l-utils rsync at

# 注意: 不要再用官网的 librealsense.pgp, 那是 2023 年的旧密钥, 见 2.3
gpg --keyserver hkps://keyserver.ubuntu.com --recv-keys FB0B24895113F120
gpg --export FB0B24895113F120 \
  | sudo tee /etc/apt/keyrings/realsense-archive-key.gpg > /dev/null

echo "deb [signed-by=/etc/apt/keyrings/realsense-archive-key.gpg] \
https://librealsense.intel.com/Debian/apt-repo $(lsb_release -cs) main" \
  | sudo tee /etc/apt/sources.list.d/librealsense.list

sudo apt update
sudo apt install -y librealsense2-utils librealsense2-dev librealsense2-udev-rules

sudo udevadm control --reload-rules && sudo udevadm trigger
sudo usermod -aG video $USER
```

装完 **注销重新登录**（或 `newgrp video`）让组权限生效。

### 2.3 你刚才遇到的 `apt update 失败`：原因已定位（Intel 侧的问题）

报错长这样：

```
W: GPG error: https://librealsense.intel.com/Debian/apt-repo noble InRelease:
   The following signatures couldn't be verified because the public key is
   not available: NO_PUBKEY FB0B24895113F120
E: The repository '... noble InRelease' is not signed.
```

**原因**：Intel 的源从 2026 年起改用新密钥 `FB0B24895113F120`
（`RealSense Debian Archive Automatic Signing Key <security@realsenseai.com>`）签名，
但官网 `https://librealsense.intel.com/Debian/librealsense.pgp` 里还是 2023 年的旧密钥
`C8B3A55A6F3EFCDE`（文件 Last-Modified 停在 2023-04-02）。密钥对不上，apt 自然拒绝。
这是 Intel 侧的疏漏，对应 issue [realsenseai/librealsense#14634](https://github.com/realsenseai/librealsense/issues/14634)。

**修复**：`install_realsense.sh` 已改为内置正确公钥，**直接重跑一次即可**（它会覆盖旧的源文件）：

```bash
sudo ./install_realsense.sh
```

旧脚本残留的源配置会被自动替换；不需要先手动删除什么。

> 已实测：换成新密钥后 `apt update` 正常拉取 `InRelease` 与 `Packages`，
> 依赖解析只多一个 Ubuntu 的 `libglfw3`，其余全是 RealSense 包。

---

## 三、验证

```bash
./check_d435.sh          # 全链路自检（环境层面）
./test_camera.sh         # 实机测试：枚举 + 真实取帧，有 [OK] 就是能用
realsense-viewer         # 图形界面，能出深度/彩色即成功
rs-enumerate-devices -s  # 命令行枚举
```

`check_d435.sh` 七项检查：USB 识别 → 链路速度 → `/dev/video*` → 权限 → SDK → 内核补丁 → 结论。
`test_camera.sh` 会真正打开设备抓深度帧，比只跑枚举更有说服力。

**本机实测结果（2026-11-13）**：

```
Device Name        Serial Number    Firmware Version
RealSense D435     317222073653     5.17.3.10

The camera is facing an object 0.309 meters away   ← 连续输出，深度流正常
```

即：驱动链路完全打通，能测距 0.309 m。（当时受 USB 2.0 带宽限制，现已换到 USB 3.2）

Python 取流并保存图片：

```bash
sudo apt install -y python3-venv
python3 -m venv ~/rs_venv && source ~/rs_venv/bin/activate
pip install pyrealsense2 numpy opencv-python     # cp312 wheel 官方已提供

python3 capture_d435.py --out ./shots
```

会输出中心点距离、相机内参，并保存 `color_*.png` / `depth_*.png` / `depth_raw_*.npy`。

---

## 四、常见问题

| 现象 | 原因 / 处理 |
|---|---|
| `apt update` 报 `NO_PUBKEY FB0B24895113F120` / 仓库未签名 | Intel 换签名密钥而官网公钥没更新，见 **2.3**；重跑 `sudo ./install_realsense.sh` |
| `realsense-viewer` 里没有设备 | ① 没重登录（video 组未生效）② udev 规则没装 ③ 相机被别的进程占用 |
| `Permission denied` 打开 `/dev/video*` | `sudo usermod -aG video $USER` 后重新登录 |
| 没有 `/dev/video*` | `sudo modprobe -r uvcvideo && sudo modprobe uvcvideo`，再拔插相机 |
| 帧率低 / 分辨率上不去 | **USB 2.0 链路**，换 USB3 口 + USB3 线，去掉 Hub |
| `xioctl(VIDIOC_STREAMON) failed` / 带宽不足 | 降低分辨率/帧率，或关掉另一路流 |
| 深度图全黑/近处红一片 | 正常现象，`depth_raw_*.npy` 里是毫米值，0 表示无效 |
| 想升级固件 | `rs-fw-update -l` 列出设备，`rs-fw-update -f xxx.bin` 刷写 |

---

## 五、ROS 2 Jazzy（已安装）

本机已装好：ROS 2 Jazzy + `ros-jazzy-realsense2-camera` **4.58.4** + `realsense2-description`。

```bash
source /opt/ros/jazzy/setup.bash
ros2 launch realsense2_camera rs_launch.py
```

**消息结构（话题、类型、字段、实测值）见 [ros2_d435_msg_structure.md](ros2_d435_msg_structure.md)**，
一键复现用：

```bash
./ros2_probe_d435.sh      # 起节点 + dump 话题/消息/TF 到 ros2_dumps/
```

常用参数：

```bash
ros2 launch realsense2_camera rs_launch.py \
  depth_module.profile:=640x480x30 rgb_camera.profile:=640x480x30 \
  align_depth.enable:=true pointcloud.enable:=true
```

话题：`/camera/camera/color/image_raw`、`/camera/camera/depth/image_rect_raw`、`/camera/camera/depth/color/points`

---

## 六、文件说明

| 文件 | 用途 |
|---|---|
| `install_realsense.sh` | 一键安装 SDK + udev + 权限（需 `sudo`） |
| `check_d435.sh` | 7 项环境自检，先跑这个定位问题 |
| `test_camera.sh` | 实机测试：枚举 + 真实抓深度帧，输出结论 |
| `capture_d435.py` | Python 取流验证，存彩色/深度图与原始深度 |
| `realsense-archive-key.asc` | 正确的 apt 签名公钥（指纹 `FB0B24895113F120`） |
| `README.md` | 本文档 |
| `ubuntu-2204-vs-2404.md` | Ubuntu 22.04 / 24.04 差异与兼容性说明 |

## 七、参考

- Intel 官方 apt 源：<https://librealsense.intel.com/Debian/apt-repo>
- librealsense 仓库与发行说明：<https://github.com/IntelRealSense/librealsense>
- Linux 发行版安装文档：<https://github.com/IntelRealSense/librealsense/blob/master/doc/distribution_linux.md>
- realsense-ros（ROS 2 封装）：<https://github.com/IntelRealSense/realsense-ros>
- 签名密钥缺失问题：<https://github.com/realsenseai/librealsense/issues/14634>
- 新签名密钥（keyserver）：<https://keyserver.ubuntu.com/pks/lookup?op=get&search=0xFB0B24895113F120>

---

## 八、RGB-D 视觉识别包（rgbd_shape_detector）

在 `src/rgbd_shape_detector/` 下另有一个纯 Python 的 ROS 2 包：
**深度图识别正方体/球体 + RGB 判定红/蓝/红蓝双色**，支持按三种正方体的已知边长
（红/蓝/混色）校验。默认按 ROBOCON 2026「女娲补天」配置：红/蓝塔基 350mm、
半红半蓝塔顶 200mm；**深度优先模式不受场地颜色干扰**（场地的红蓝启动区和方块同色）。
⚠️ **只识别单体摆放的物体**：两个方块叠放时点云会合并成一块、整摞被过滤（不报错也不出
结果），需要逐个识别时请分开摆放；详见包内 README 的 1.2 节。
详细文档见 [`src/rgbd_shape_detector/README.md`](src/rgbd_shape_detector/README.md)。

```bash
cd ~/Desktop/depth_camera_workspace   # 分支根目录（colcon 工作区）
source /opt/ros/jazzy/setup.bash
colcon build --packages-select rgbd_shape_detector --symlink-install
source install/setup.bash

# 相机 + 检测（自动带 align_depth）
ros2 launch rgbd_shape_detector camera_with_detector.launch.py rviz:=true

# 没有实物时用合成场景自测
ros2 launch rgbd_shape_detector demo_sim.launch.py

# 合成场景批测（形状/颜色准确率）
ros2 run rgbd_shape_detector benchmark_synthetic --trials 100

# 结果话题
ros2 topic echo /rgbd_shape_detector/detections --once
rqt_image_view /rgbd_shape_detector/annotated_image
```


### 8.1 只认三类规定立方体的严格版（`rgbd_single_cube_only`）

同一工作区里还有一个**完全独立**的严格版包（不依赖上面的包，自带完整流程和界面）：
**只发布**红色/蓝色（0.35 m）
和红蓝混色（0.20 m）三种规定立方体；球体、未知形状、其他颜色、边长不匹配的全部丢弃。

```bash
colcon build --packages-select rgbd_single_cube_only --symlink-install
source install/setup.bash
ros2 launch rgbd_single_cube_only cube_only.launch.py
```

距离用**已知边长 + 可见面片**估计物体中心（考虑转角），不是可见表面的距离。
话题在 `/rgbd_cube_only/...`（JSON、N×3 矩阵、标注图、markers），监控界面复用
`rgbd_shape_detector` 的 dashboard。详见
[`src/rgbd_single_cube_only/README.md`](src/rgbd_single_cube_only/README.md)。
