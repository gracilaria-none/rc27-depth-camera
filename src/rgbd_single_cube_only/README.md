# rgbd_single_cube_only

> **只识别三类规定立方体**的独立版本：**不依赖其他包**，本包内自带完整的深度优先流程
> （支撑面拟合 → 高度筛选 → 三维跳变切边 → 连通域 → 形状/尺寸/颜色）和监控界面，
> 只在发布前加一道严格过滤。

## 保留什么

| 类别 | 条件 |
|---|---|
| 红色立方体 | `shape=cube`、`color=red`、边长命中红档（默认 0.35 m） |
| 蓝色立方体 | `shape=cube`、`color=blue`、边长命中蓝档（默认 0.35 m） |
| 红蓝混色立方体 | `shape=cube`、`color=mixed`、边长命中混色档（默认 0.20 m） |

**其余全部丢弃**：球体、未知形状、未知颜色、边长不匹配任何档位的物体、以及
“原本双色但尺寸只命中 0.35 档”的物体（`color_conflict` 且被几何回退成红/蓝）。

> 只识别**单体摆放**的物体；两个方块叠放时点云会合并成一块、整摞被过滤。

## 距离怎么算（用已知边长估计物体中心）

距离不是直接取深度值，也不是可见点云的中位点，而是**用已知边长估计物体中心**后
到相机的距离：

1. 深度图反投影得到可见面的三维点与平面（`n·p = d`，法向朝相机，`d < 0`）；
2. 已知该立方体边长 `s`（红/蓝 0.35 m、混色 0.20 m），中心在可见面内侧 `s/2`：
   `n·c = d - s/2`；
3. 对最多 3 个**不同朝向**的面片做最小二乘（切向位置由可见点中位点约束）；
4. `distance = ‖c‖`，即相机光心到物体中心的直线距离。

这样物体转过角度、只看到一个面或两个面时，报出的都是到**中心**的距离；旧算法
（可见点中位点）会偏近约 `s/2`。JSON 里的 `centroid` 也是这个中心。

## 构建

```bash
cd ~/Desktop/depth_camera_workspace      # 分支根目录
source /opt/ros/jazzy/setup.bash
colcon build --packages-select rgbd_single_cube_only --symlink-install
source install/setup.bash
```

## 运行

```bash
# 相机 + 严格节点 + 监控界面（一条命令）
ros2 launch rgbd_single_cube_only cube_only.launch.py

# 不开界面
ros2 launch rgbd_single_cube_only cube_only.launch.py dashboard:=false

# 换配置（三种边长、话题、界面开关）
ros2 launch rgbd_single_cube_only cube_only.launch.py config:=/path/to/my.json
```

只跑节点（相机已在别处运行）：

```bash
ros2 run rgbd_single_cube_only cube_only --ros-args -p config_file:=$PWD/src/rgbd_single_cube_only/config/cube_only.json
```

## 话题（节点名 `rgbd_cube_only`）

| 话题 | 类型 | 内容 |
|---|---|---|
| `/rgbd_cube_only/detections` | `std_msgs/String` | JSON，只含保留的三类立方体（带全部中间量） |
| `/rgbd_cube_only/object_matrix` | `Float64MultiArray` | N×3 `[类型码, 距离m, 角度]`，近→远 |
| `/rgbd_cube_only/annotated_image` | `sensor_msgs/Image` | 标注图 |
| `/rgbd_cube_only/markers` | `MarkerArray` | RViz 标记 |

类型码定义见本包 `object_matrix.py`：`1` 红立方、`2` 蓝立方、`3` 混色立方。

## 配置

[`config/cube_only.json`](config/cube_only.json) 只写差异项（三种边长、`require_match`、
话题、`enable_dashboard`），其余参数用本包代码默认值。

## 测试

```bash
python3 -m pytest src/rgbd_single_cube_only/test -q
```

过滤器用例覆盖：三类规定立方体保留、球/未知/错误尺寸丢弃、0.35 双色物体丢弃、
200mm 红物体按几何优先保留为 mixed、过滤后重新编号。
