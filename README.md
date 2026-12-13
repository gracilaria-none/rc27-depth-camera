# rc27-depth-camera · 分支目录

ROBOCON 2026「女娲补天」视觉识别（Intel RealSense D435）的归档仓库。

**`main` 分支只放这份目录，不放任何代码。** 每件交付物各占一个分支，代码、文档与安装说明都在该分支里。

## 目录

| 分支 | 类型 | 交付物 | 一句话效果 |
| --- | --- | --- | --- |
| [`rgbd_single_shape_detector`](https://github.com/gracilaria-none/rc27-depth-camera/tree/rgbd_single_shape_detector) | ROS 2 包 | RGB-D 单体方块/球识别 | 深度找物体 + RGB 判红/蓝/混合，按 350/350/200 mm 尺寸校验；发布 JSON / N×3 矩阵 / 标注图，带 PyQt5 监控界面；**只识别单体摆放，叠放不识别** |
| [`rgbd_single_cube_only`](https://github.com/gracilaria-none/rc27-depth-camera/tree/rgbd_single_cube_only) | ROS 2 包 | 三类规定立方体严格版 | **独立包**，只输出红/蓝（0.35 m）和红蓝混色（0.20 m）三种立方体；距离用已知边长估计**几何中心** |
| [`rgbd_cube_and_tower`](https://github.com/gracilaria-none/rc27-depth-camera/tree/rgbd_cube_and_tower) | ROS 2 包 | 单立方体 + 叠放/塔 | 三类规定单立方体 + 蓝红/红蓝/蓝蓝/红红叠放 + 红塔/蓝塔（塔色由小立方体上半决定）；**独立包**，允许上下层横向错位 |
| [`rgbd_cube_and_tower_rt`](https://github.com/gracilaria-none/rc27-depth-camera/tree/rgbd_cube_and_tower_rt) | ROS 2 包（C++/Python） | 移动相机实时版 | C++/pybind11 深度优先，移动相机逐帧更新支撑面；单立方体 + 叠放/塔；无相机合成演示 |

## 各交付物的具体效果

### `rgbd_single_shape_detector` · RGB-D 单体方块/球识别

分支根目录就是 ROS 2 工作区：D435 安装/诊断文档、脚本和实测数据在根目录，包在
`src/rgbd_shape_detector/`，检查报告在 `src/rgbd_shape_detector/reports/program-check/`。

- **深度优先**：支撑面拟合（地面/L1/L2）→ 高度筛选 → 三维跳变切边 → 二维连通域，
  避开 ROBOCON 场地本身的红蓝色块；
- **形状**：球模型 vs 面片模型残差对比；`multifacet` 要求至少 2 个不同朝向的面片；
- **尺寸**：红/蓝 0.35 m、混色 0.20 m 三种边长校验，尺寸唯一命中时几何优先；
- **输出**：`~/detections`（JSON，含 `status`、各类丢弃计数、耗时）、`~/object_matrix`
  （N×3，按距离由近到远）、`~/annotated_image`、`~/markers`；
- **界面**：PyQt5 只读窗口，标注图 + 深度伪彩色 + 目标表 + 矩阵，`enable_dashboard`
  开关（默认开，机器人无显示器时关）；
- **限制**：只识别**单体摆放**的物体；两个方块叠放时点云会合并成一块、整摞被过滤，
  两个都不报（详见分支 README 的 1.2 节）；
- 117 个测试，D435 真机验证。

### `rgbd_single_cube_only` · 三类规定立方体严格版

**独立的 ROS 2 包**（不依赖上面的包，包内自带完整深度优先流程、配置、监控界面和过滤器）。
只输出三类：

| 类别 | 条件 |
| --- | --- |
| 红色立方体 | `cube` + `red` + 边长 0.35 m |
| 蓝色立方体 | `cube` + `blue` + 边长 0.35 m |
| 红蓝混色立方体 | `cube` + `mixed` + 边长 0.20 m |

- **严格过滤**：球体、未知形状、未知颜色、尺寸不匹配的全部丢弃；双色但尺寸只命中
  0.35 m 档的物体也丢弃；
- **距离 = 到立方体几何中心**：用已知边长 `s` 和可见面片平面（`n·p = d`，法向朝相机）
  反推中心 `n·c = d - s/2`，最多 3 个不同朝向做最小二乘；物体转动时不会偏向可见表面；
- **输出**：`/rgbd_cube_only/detections`、`/rgbd_cube_only/object_matrix`、
  `/rgbd_cube_only/annotated_image`、`/rgbd_cube_only/markers`；
- **配置**：`src/rgbd_single_cube_only/config/cube_only.json`；
- 10 个测试，D435 真机验证（红 1.30 m / 蓝 1.84 m / 混色 0.73 m）。


### `rgbd_cube_and_tower` · 单立方体 + 叠放/塔

**独立包**（不依赖其他包）。在保留三类单立方体的基础上，新增叠放：

| 类别 | 条件 |
| --- | --- |
| 蓝红叠放 | 两层 0.35 m：下蓝上红 |
| 红蓝叠放 | 两层 0.35 m：下红上蓝 |
| 蓝蓝叠放 | 两层 0.35 m：上下都蓝 |
| 红红叠放 | 两层 0.35 m：上下都红 |
| 红塔 / 蓝塔 | 0.35 + 0.35 + 0.20 m，塔色由 0.20 m 小立方体**上半**（顶面 + 侧面上半）决定 |

- **叠放判定**：高度 ≥ 0.55 m 的连通域按高度分层（0.70 m 两层 / 0.90 m 完整塔，容差 ±0.12 m），逐层取红蓝占比；
- **允许错位**：每层各自用面片 + 已知边长估中心，叠放体中心 = 各层中心平均；
- **输出**：`/rgbd_cube_and_tower/...`；矩阵类型码 20–25（20 蓝红、21 红蓝、22 蓝蓝、23 红红、24 红塔、25 蓝塔）；
- 22 个测试（含两层四类、红/蓝塔、上下层错位、中心距离）。


### `rgbd_cube_and_tower_rt` · 移动相机实时版

**C++17/pybind11 + Python** 的独立包：深度优先的移动相机 RGB-D 检测。

- 单立方体（红/蓝 0.35 m、混色 0.20 m）+ 叠放（蓝红/红蓝/蓝蓝/红红）+ 红塔/蓝塔，
  类型码与 `rgbd_cube_and_tower` 一致（1/2/3、20–25）；
- 移动相机：逐帧更新支撑面法向、RGB/深度时间戳配对、只保留最新待处理帧、
  帧龄预算（`max_frame_age_ms`）；
- C++ 几何核心（反投影/支撑面/分层）+ Python ROS 节点；带合成相机与 benchmark，
  无相机可演示（`source:=synthetic`）；
- `dashboard:=true` 与 `benchmark --compare` 是可选项，需要把 `rgbd_cube_and_tower`
  也 clone 到同一工作区的 `src/` 下；
- `colcon test`：35 项 0 失败。

## 取用与安装

`main` 上没有代码。按需要的交付物 checkout 对应分支：

```bash
# 完整版：方块 + 球 + 红蓝混色，带 D435 安装/诊断资料
git clone -b rgbd_single_shape_detector git@github.com:gracilaria-none/rc27-depth-camera.git
cd rc27-depth-camera
source /opt/ros/jazzy/setup.bash
colcon build --packages-select rgbd_shape_detector --symlink-install
source install/setup.bash
ros2 launch rgbd_shape_detector camera_with_detector.launch.py

# 严格版：只认三类规定立方体（独立包）
git clone -b rgbd_single_cube_only git@github.com:gracilaria-none/rc27-depth-camera.git
cd rc27-depth-camera
source /opt/ros/jazzy/setup.bash
colcon build --packages-select rgbd_single_cube_only --symlink-install
source install/setup.bash
ros2 launch rgbd_single_cube_only cube_only.launch.py

# 单立方体 + 叠放/塔（独立包）
git clone -b rgbd_cube_and_tower git@github.com:gracilaria-none/rc27-depth-camera.git
cd rc27-depth-camera
source /opt/ros/jazzy/setup.bash
colcon build --packages-select rgbd_cube_and_tower --symlink-install
source install/setup.bash
ros2 launch rgbd_cube_and_tower cube_and_tower.launch.py

# 移动相机实时版（C++/Python，独立包）
git clone -b rgbd_cube_and_tower_rt git@github.com:gracilaria-none/rc27-depth-camera.git
cd rc27-depth-camera
source /opt/ros/jazzy/setup.bash
colcon build --packages-select rgbd_cube_and_tower_rt --symlink-install
source install/setup.bash
ros2 launch rgbd_cube_and_tower_rt cube_and_tower.launch.py source:=synthetic
```

各分支 README 有该交付物的完整安装步骤与验证方法。

## 维护约定

- 每个分支的根目录 = 完整工作区；新增交付物时新建分支，并在上表补一行；
- `main` 只做索引，不放代码。
