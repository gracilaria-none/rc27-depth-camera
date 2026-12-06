# 分支目录索引

本仓库用「目录」表示分支：根目录下每个目录是一个独立分支的工作区。
本目录（`main/`）只放这份索引，不含代码。

| 分支目录 | 实现了什么 |
|---|---|
| `main/` | 分支索引（本文件），不含代码 |
| `rgbd_single_shape_detector/` | 当前主分支：ROS 2 Jazzy 的 RGB-D 方块/球识别包 `rgbd_shape_detector`。深度优先找物体（支撑面拟合 → 高度筛选 → 三维跳变切边 → 连通域），RGB 判红/蓝/混色，按 350/350/200 mm 三种方块尺寸做几何校验；发布 JSON、N×3 物体矩阵、标注图和 RViz markers，带 PyQt5 只读监控界面（标注图 + 深度伪彩色 + 目标表 + 矩阵）。**只识别单体摆放的物体，叠放不识别**。 |
| （以后新增） | 在根目录建新目录，并在上表补一行说明。 |

## 当前分支怎么跑

```bash
cd rgbd_single_shape_detector
source /opt/ros/jazzy/setup.bash
colcon build --packages-select rgbd_shape_detector --symlink-install
source install/setup.bash
ros2 launch rgbd_shape_detector camera_with_detector.launch.py
```
