# rc27-depth-camera · 分支目录

ROBOCON 2026「女娲补天」视觉识别（Intel RealSense D435）的归档仓库。

**`main` 分支只放这份目录，不放任何代码。** 每件交付物各占一个分支，代码、文档与安装说明都在该分支里。

## 目录

| 分支 | 类型 | 交付物 | 一句话效果 |
| --- | --- | --- | --- |
| [`rgbd_single_shape_detector`](https://github.com/gracilaria-none/rc27-depth-camera/tree/rgbd_single_shape_detector) | ROS 2 包 ×2 | RGB-D 单体识别 + 三类立方体严格版 | 深度找物体 + RGB 判红/蓝/混合，按 350/350/200 mm 尺寸校验；发布 JSON / N×3 矩阵 / 标注图，带 PyQt5 监控界面；**只识别单体摆放，叠放不识别** |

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

分支里还有严格版 **`rgbd_single_cube_only`**：**完全独立**（不依赖前一个包，自带完整流程
和监控界面），只发布红色/蓝色（0.35 m）和红蓝混色（0.20 m）三种规定立方体；球体、未知形状、其他颜色、
边长不匹配的全部丢弃。单独启动：

```bash
ros2 launch rgbd_single_cube_only cube_only.launch.py
```

话题在 `/rgbd_cube_only/...`，监控界面复用同一 dashboard；过滤器单测 5 个。

## 取用与安装

`main` 上没有代码。按需要的交付物 checkout 对应分支：

```bash
git clone -b rgbd_single_shape_detector git@github.com:gracilaria-none/rc27-depth-camera.git
cd rc27-depth-camera
source /opt/ros/jazzy/setup.bash
colcon build --packages-select rgbd_shape_detector --symlink-install
source install/setup.bash
ros2 launch rgbd_shape_detector camera_with_detector.launch.py
```

各分支 README 有该交付物的完整安装步骤与验证方法。

## 维护约定

- 每个分支的根目录 = 完整工作区；新增交付物时新建分支，并在上表补一行；
- `main` 只做索引，不放代码。
