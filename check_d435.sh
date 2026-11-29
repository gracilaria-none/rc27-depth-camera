#!/usr/bin/env bash
#
# D435 连接自检: USB 速度 / 设备节点 / 权限 / SDK / 固件
# 用法: ./check_d435.sh
#
set -uo pipefail

ok()   { printf '\033[1;32m  [OK] %s\033[0m\n' "$*"; }
bad()  { printf '\033[1;31m  [!!] %s\033[0m\n' "$*"; }
warn() { printf '\033[1;33m  [??] %s\033[0m\n' "$*"; }
sec()  { printf '\n\033[1;36m== %s ==\033[0m\n' "$*"; }

echo "主机: $(hostname)  内核: $(uname -r)  $(. /etc/os-release && echo "$PRETTY_NAME")"

sec "1. USB 识别"
if lsusb | grep -qiE "8086:(0b07|0b3a|0b5c|0b5b|0b64)"; then
    lsusb | grep -iE "8086:(0b07|0b3a|0b5c|0b5b|0b64)" | sed 's/^/  /'
    ok "RealSense 设备在线"
else
    bad "未发现 RealSense 设备 (lsusb 无 8086:0b07)"
    echo "     排查: 换线/换口; dmesg | tail -30 查看枚举日志"
fi

sec "2. USB 链路速度 (决定可用分辨率/帧率)"
found=0
for d in /sys/bus/usb/devices/*/idVendor; do
    dir=$(dirname "$d")
    [[ "$(cat "$d" 2>/dev/null)" == "8086" ]] || continue
    pid=$(cat "$dir/idProduct" 2>/dev/null)
    [[ "$pid" =~ ^0b(07|3a|5b|5c|64)$ ]] || continue
    found=1
    speed=$(cat "$dir/speed" 2>/dev/null)
    version=$(cat "$dir/version" 2>/dev/null | tr -d ' ')
    serial=$(cat "$dir/serial" 2>/dev/null)
    echo "  设备: $(basename "$dir")   产品: $(cat "$dir/product" 2>/dev/null | tr -s ' ')"
    echo "  速率: ${speed} Mbps    USB 版本: ${version}    序列号: ${serial:-<空>}"
    if [[ "$speed" == "5000" || "$speed" == "10000" || "$speed" == "20000" ]]; then
        ok "USB 3.x SuperSpeed (${speed} Mbps)"
    else
        bad "USB 2.0 链路 (${speed} Mbps)! D435 需要 USB 3.0"
        echo "     -> 带宽只有 USB3 的 1/10, 深度/彩色同时开时分辨率与帧率受限"
        echo "     -> 请直连笔记本/主板的 USB 3.0 蓝色接口，使用随附 USB3 数据线，不要经 USB2 Hub"
    fi
done
[[ $found -eq 1 ]] || warn "没有匹配到 RealSense 设备节点"

sec "3. 视频节点 /dev/video*"
shopt -s nullglob
vids=(/dev/video*)
if ((${#vids[@]} > 0)); then
    ok "存在 ${#vids[@]} 个视频节点: ${vids[*]}"
    if command -v v4l2-ctl >/dev/null; then
        for v in "${vids[@]}"; do
            printf '  %-14s %s\n' "$v" "$(v4l2-ctl -d "$v" --info 2>/dev/null | grep -m1 'Card type' | sed 's/.*: //')"
        done
    fi
else
    bad "没有 /dev/video* 节点"
    srcnt=$(ls -1 /sys/class/video4linux/ 2>/dev/null | wc -l)
    if ((srcnt > 0)); then
        echo "     但内核已注册 ${srcnt} 个 video 设备 (sysfs 可见), 说明是 udev 没建节点或处于容器/沙箱中"
        echo "     -> sudo udevadm trigger --subsystem-match=video4linux"
        echo "     -> sudo modprobe -r uvcvideo && sudo modprobe uvcvideo  然后拔插相机"
    else
        echo "     内核也没有 video 设备 -> sudo modprobe uvcvideo; dmesg | tail -30 看报错"
    fi
fi
shopt -u nullglob

sec "4. 权限"
echo "  当前用户: $(whoami), 组: $(id -nG)"
if id -nG | grep -qw video; then
    ok "已属于 video 组"
else
    bad "不属于 video 组 -> sudo usermod -aG video \$USER 后重新登录"
fi
rules=""
for f in /lib/udev/rules.d/*realsense*rules /etc/udev/rules.d/*realsense*rules; do
    [[ -f "$f" ]] && { rules="$f"; break; }
done
if [[ -n "$rules" ]]; then
    ok "udev 规则已安装: $rules"
else
    bad "缺少 realsense 的 udev 规则 -> sudo apt install librealsense2-udev-rules"
fi

sec "5. SDK"
if command -v rs-enumerate-devices >/dev/null; then
    ok "librealsense: $(dpkg-query -W -f='${Version}' librealsense2 2>/dev/null || echo 已安装)"
    echo "  --- rs-enumerate-devices -s ---"
    rs-enumerate-devices -s 2>&1 | sed 's/^/  /' | head -20
else
    bad "未安装 librealsense2 -> 运行 sudo ./install_realsense.sh"
fi

sec "6. 内核补丁模块 (可选特性, 非必需)"
if lsmod | grep -q '^uvcvideo'; then
    if [[ -n "$(ls -d /lib/modules/"$(uname -r)"/updates/dkms 2>/dev/null)" ]]; then
        ok "检测到 dkms 补丁模块目录 (硬件时间戳/HDR 等特性可用)"
    else
        warn "使用系统自带 uvcvideo (无补丁): 深度/彩色/红外流正常, 仅缺少硬件时间戳等高级特性"
    fi
fi

sec "7. 绿色提示"
echo "  能出图的标准: 上面 1/2/3/4/5 项全部 OK, 且 'realsense-viewer' 能打开画面。"
echo "  若第 2 项是 USB 2.0, 请先解决链路问题再看其它现象。"
