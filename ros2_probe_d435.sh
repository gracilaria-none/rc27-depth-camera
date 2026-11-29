#!/usr/bin/env bash
#
# 启动 realsense2_camera，dump 真实的话题与消息结构
# 用法: ./ros2_probe_d435.sh
# 产物: ros2_dumps/
#
set -uo pipefail

ok()  { printf '\033[1;32m  [OK] %s\033[0m\n' "$*"; }
bad() { printf '\033[1;31m  [!!] %s\033[0m\n' "$*"; }
sec() { printf '\n\033[1;36m== %s ==\033[0m\n' "$*"; }

SETUP=/opt/ros/jazzy/setup.bash
[[ -f "$SETUP" ]] || { bad "没找到 $SETUP"; exit 1; }
# ROS 的 setup.bash 不是 nounset 安全的，source 期间先关掉 -u
set +u
# shellcheck disable=SC1090
source "$SETUP"
set -u

ros2 pkg prefix realsense2_camera >/dev/null 2>&1 || {
    bad "缺 realsense2_camera: sudo apt install -y ros-jazzy-realsense2-camera"
    exit 1
}

mkdir -p ros2_dumps
DUMP=ros2_dumps

sec "1. 启动节点（pointcloud + align 打开，USB2 下给足启动时间）"
ros2 launch realsense2_camera rs_launch.py \
    pointcloud.enable:=true align_depth.enable:=true > "$DUMP/node.log" 2>&1 &
NODE_PID=$!
# launch 的 PID 杀不掉子节点，必须按进程名清理，否则残留节点会抢设备
trap 'kill $NODE_PID 2>/dev/null; pkill -f "[r]ealsense2_camera_node" 2>/dev/null; wait $NODE_PID 2>/dev/null' EXIT

for _ in $(seq 1 40); do
    sleep 1
    ros2 topic list 2>/dev/null | grep -q "camera/camera/depth/image_rect_raw" && break
done
if ! ros2 topic list 2>/dev/null | grep -q "camera/camera/depth/image_rect_raw"; then
    bad "节点未起来，日志尾部："; tail -25 "$DUMP/node.log"; exit 1
fi
ok "节点已就绪"

sec "2. 节点与话题（真实类型）"
ros2 node list 2>/dev/null | tee "$DUMP/nodes.txt"
echo "  ---"
ros2 topic list -t 2>/dev/null | grep -i camera | sort | tee "$DUMP/topics.txt"

sec "3. 各消息的实际结构"
python3 ros2_probe_msgs.py 2>&1 | tee "$DUMP/messages.txt"

sec "4. TF 坐标系"
timeout 4 ros2 run tf2_ros tf2_echo camera_link camera_depth_optical_frame 2>/dev/null \
    | head -10 | tee "$DUMP/tf.txt"

sec "5. 实际帧率（USB2 下 1280x720 只有 ~6Hz）"
timeout 8 ros2 topic hz /camera/camera/depth/image_rect_raw 2>&1 | tail -3

echo
ok "原始 dump 在 $(pwd)/$DUMP/"
