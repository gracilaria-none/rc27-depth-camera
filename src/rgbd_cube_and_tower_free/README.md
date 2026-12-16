# rgbd_cube_and_tower_free

ROS 2 Jazzy 独立 RGB-D 立方体与塔检测包。无需地面、预先标定相机高度、历史帧或 IMU。
Python 节点和 C++ 扩展 `_rgbd_free_geometry` 均由本包构建，不需要其他立方体检测包。

## 构建与启动

在工作区根目录执行，需安装 ROS 2、colcon、OpenCV、NumPy、pybind11 及 package.xml 所列依赖。

```bash
source /opt/ros/jazzy/setup.bash
colcon build --packages-select rgbd_cube_and_tower_free --symlink-install
source install/setup.bash
ros2 launch rgbd_cube_and_tower_free cube_and_tower.launch.py source:=synthetic
```

模拟源默认无地面，循环发布带深度噪声与空洞的三目标场景。改用真实输入时，停止模拟源，选择：

- `source:=external`（默认）：已有彩色图、对齐至彩色坐标的深度图和 CameraInfo。回放时可加 `use_sim_time:=true`。
- `source:=realsense`：额外需要 realsense2_camera，自动开启彩深对齐。

配置见 `config/cube_and_tower.json`，支持 `config:=/绝对路径/配置.json` 覆盖部分字段。
默认输入为 `/camera/camera/color/image_raw`、`/camera/camera/aligned_depth_to_color/image_raw`、
`/camera/camera/color/camera_info`。深度 16UC1 默认毫米、32FC1 默认米。

## 输出与算法

话题前缀 `/rgbd_cube_and_tower_free/`：`detections`（JSON）、`object_matrix`（按距离升序的类型码、中心距离米、水平角）、
`annotated_image`（BGR8）、`markers`（RViz），以及可选的 `debug/color_mask`。
单体红、蓝、混色分别为 1、2、3；自下而上蓝红、红蓝、蓝蓝、红红分别为 20–23；红塔、蓝塔为 24、25。

1. 逐帧按红蓝 HSV、色差和有效深度选取前景。按深度跳变切分相邻目标，排除边界与背景深度大面积连续的平面色块。
2. 仅在目标区域内采样三维点，每次最多 1600 个。拟合目标可见面，从主面法向和外接矩形的两条轴中选取最接近相机上方的轴。没有全图地面搜索或失败后的第二次检测。
3. 沿局部上方向投影，以 0.5% 和 99.5% 分位数估算可见总高度。按每层尺寸和颜色检查两层 35 cm 大块或带 20 cm 小块的塔，塔色取小块上半部。单体检查面尺寸、长宽比和球形特征。
4. 中心在相机光学系表示。用最大已接受候选的上方向估算本帧水平面，投影相机 +X 为零，向前为正，默认弧度。该角不是世界坐标航向。

**使用边界**：需要可靠的红蓝颜色、与彩色图对齐的深度及足够完整的目标轮廓。目标应直立、相机不能大角度侧翻或俯视，否则可能选错竖轴。
暗光漏检可调低 `min_chroma`（默认 90，近似 RGB 最大通道与最小通道之差）。同色背景粘连、底部被截断、层间大块深度缺失会影响分层。
无有效深度时输出空列表，不沿用上一帧结果。完全断流需下游检查时间戳。

## 离线验收

```bash
colcon test --packages-select rgbd_cube_and_tower_free --return-code-on-test-failure
colcon test-result --test-result-base build/rgbd_cube_and_tower_free/test_results --verbose
ros2 run rgbd_cube_and_tower_free benchmark --frames 120 --check
ros2 run rgbd_cube_and_tower_free benchmark --frames 120 --floor --check
ROS_DOMAIN_ID=113 python3 src/rgbd_cube_and_tower_free/test/check_stream.py --frames 300
```

基准覆盖九类目标、错位、多目标及空场，要求类型与数量一致、最大距离误差不超过 5 cm、核心 P95 小于 33.33 ms。
流测试使用空闲的本机 ROS 域，要求至少 29 Hz、发布至 JSON 接收 P95 不超过 33.33 ms、图像和标记时间戳匹配率至少 95%。
模拟延迟不包含实机曝光、传输和深度对齐耗时。
