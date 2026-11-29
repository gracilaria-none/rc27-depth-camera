#!/usr/bin/env bash
#
# D435 实机测试：验证 SDK 能打开设备并真实取到深度帧
# 用法: ./test_camera.sh
#
set -uo pipefail

ok()   { printf '\033[1;32m  [OK] %s\033[0m\n' "$*"; }
bad()  { printf '\033[1;31m  [!!] %s\033[0m\n' "$*"; }
sec()  { printf '\n\033[1;36m== %s ==\033[0m\n' "$*"; }

FAIL=0

sec "1. 视频节点"
shopt -s nullglob
vids=(/dev/video*)
if ((${#vids[@]} > 0)); then
    ok "存在 ${#vids[@]} 个节点"
    ls -l "${vids[@]}" | awk '{print "     ", $1, $3":"$4, $NF}' | head -8
else
    bad "无 /dev/video*"; FAIL=1
fi
shopt -u nullglob

sec "2. USB 链路"
for d in /sys/bus/usb/devices/*/idVendor; do
    dir=$(dirname "$d")
    [[ "$(cat "$d" 2>/dev/null)" == "8086" ]] || continue
    spd=$(cat "$dir/speed" 2>/dev/null)
    echo "     产品: $(cat "$dir/product" 2>/dev/null | tr -s ' ')"
    echo "     速率: ${spd} Mbps   序列号: $(cat "$dir/serial" 2>/dev/null)"
    if [[ "$spd" == "5000" || "$spd" == "10000" ]]; then
        ok "USB 3.x"
    else
        bad "USB 2.0 —— 能出图但分辨率和帧率受限"
    fi
done

sec "3. SDK 设备枚举"
if command -v rs-enumerate-devices >/dev/null; then
    out=$(rs-enumerate-devices -s 2>&1)
    echo "$out" | sed 's/^/     /'
    if grep -qi "No device detected" <<<"$out"; then
        bad "SDK 看不到设备"; FAIL=1
    else
        ok "SDK 已识别设备"
    fi
else
    bad "未安装 librealsense2-utils"; FAIL=1
fi

sec "4. 设备详细参数"
rs-enumerate-devices -c 2>/dev/null | grep -E "Product Line|Serial Number|Firmware Version|Usb Type Descriptor|Recommended|Physical Port" | sed 's/^/     /' | head -8

sec "5. 真实取帧（深度流，最多 20 秒）"
set +e
cap=$(timeout 20 rs-hello-realsense 2>&1 | tr '\r' '\n')
set -e
nframes=$(grep -cE "facing an object" <<<"$cap")
if ((nframes > 0)); then
    last=$(grep -E "facing an object" <<<"$cap" | tail -1 | sed 's/^ *//')
    ok "已取到 ${nframes} 帧深度数据"
    echo "     最近一帧: ${last}"
else
    bad "取帧失败"
    echo "$cap" | tail -8 | sed 's/^/     /'
    FAIL=1
fi

sec "6. V4L2 节点直读"
if command -v v4l2-ctl >/dev/null && ((${#vids[@]} > 0)); then
    if v4l2-ctl -d "${vids[0]}" --get-fmt-video >/dev/null 2>&1; then
        ok "可以直接读 ${vids[0]}"
    else
        bad "无法打开 ${vids[0]} (权限?) —— sudo usermod -aG video \$USER 后需重新登录"
        FAIL=1
    fi
fi

echo
if ((FAIL == 0)); then
    printf '\033[1;32m结论: 相机可用 ✅  接着跑 realsense-viewer 看画面\033[0m\n'
else
    printf '\033[1;31m结论: 有项目失败，见上面 [!!] 提示\033[0m\n'
fi
exit $FAIL
