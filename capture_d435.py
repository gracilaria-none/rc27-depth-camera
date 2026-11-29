#!/usr/bin/env python3
"""
D435 取流验证 + 保存图片
=========================================
依赖:
    pip install pyrealsense2 numpy opencv-python

用法:
    python3 capture_d435.py                 # 默认保存到 ./shots
    python3 capture_d435.py --frames 60 --out ./data

产物:
    shots/color_<时间>.png    彩色图
    shots/depth_<时间>.png    深度伪彩图 (近红远蓝)
    shots/depth_raw_<时间>.npy  原始深度(毫米, uint16)
"""
import argparse
import datetime as dt
import os
import sys

try:
    import cv2
    import numpy as np
    import pyrealsense2 as rs
except ImportError as e:
    sys.exit(
        f"缺少依赖: {e.name}\n"
        "请先安装:\n"
        "  sudo apt install -y python3-venv python3-pip\n"
        "  python3 -m venv ~/rs_venv && source ~/rs_venv/bin/activate\n"
        "  pip install pyrealsense2 numpy opencv-python"
    )


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--width", type=int, default=640)
    ap.add_argument("--height", type=int, default=480)
    ap.add_argument("--fps", type=int, default=30)
    ap.add_argument("--frames", type=int, default=30, help="预热帧数, 丢弃前 N 帧")
    ap.add_argument("--out", default="shots")
    args = ap.parse_args()

    cfg = rs.config()
    # USB2 链路下把 fps 降到 15 / 分辨率降到 424x240 会更稳
    cfg.enable_stream(rs.stream.depth, args.width, args.height, rs.format.z16, args.fps)
    cfg.enable_stream(rs.stream.color, args.width, args.height, rs.format.bgr8, args.fps)

    pipe = rs.pipeline()
    try:
        profile = pipe.start(cfg)
    except RuntimeError as e:
        print(f"[错误] 启动管线失败: {e}", file=sys.stderr)
        print("排查: 1) 是否插在 USB3 口  2) 是否有其它程序占用(realsense-viewer?)"
              "  3) 运行 ./check_d435.sh", file=sys.stderr)
        return 1

    align = rs.align(rs.stream.color)
    dev = profile.get_device()
    print(f"设备: {dev.get_info(rs.camera_info.name)}")
    print(f"序列号: {dev.get_info(rs.camera_info.serial_number)}")
    print(f"固件: {dev.get_info(rs.camera_info.firmware_version)}")
    print(f"USB: {dev.get_info(rs.camera_info.usb_type_descriptor)}")

    try:
        for _ in range(args.frames):
            pipe.wait_for_frames()

        fs = align.process(pipe.wait_for_frames())
        depth = fs.get_depth_frame()
        color = fs.get_color_frame()
        if not depth or not color:
            print("[错误] 未取到完整帧", file=sys.stderr)
            return 1

        depth_img = np.asanyarray(depth.get_data())
        color_img = np.asanyarray(color.get_data())

        os.makedirs(args.out, exist_ok=True)
        ts = dt.datetime.now().strftime("%Y%m%d_%H%M%S")

        cpath = os.path.join(args.out, f"color_{ts}.png")
        dpath = os.path.join(args.out, f"depth_{ts}.png")
        npath = os.path.join(args.out, f"depth_raw_{ts}.npy")
        cv2.imwrite(cpath, color_img)
        np.save(npath, depth_img)
        cv2.imwrite(dpath, cv2.applyColorMap(
            cv2.convertScaleAbs(depth_img, alpha=0.03), cv2.COLORMAP_JET))

        h, w = depth_img.shape
        center = depth.get_distance(w // 2, h // 2)
        intr = depth.profile.as_video_stream_profile().get_intrinsics()
        print(f"\n中心深度: {center * 1000:.0f} mm")
        print(f"内参: fx={intr.fx:.2f} fy={intr.fy:.2f} "
              f"cx={intr.ppx:.2f} cy={intr.ppy:.2f} 畸变={intr.model}")
        print(f"已保存:\n  {cpath}\n  {dpath}\n  {npath}")
    finally:
        pipe.stop()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
