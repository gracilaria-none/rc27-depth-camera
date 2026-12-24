"""Exercise the installed ROS launch and its four default outputs on localhost."""

import argparse
from collections import Counter
import json
import os
import signal
import subprocess
import time

import numpy as np
from rcl_interfaces.msg import Log
import rclpy
from sensor_msgs.msg import Image
from std_msgs.msg import Float64MultiArray, String
from visualization_msgs.msg import MarkerArray


PKG = 'rgbd_cube_and_tower_arm'


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--frames', type=int, default=180)
    parser.add_argument('--dashboard', action='store_true')
    opts = parser.parse_args()
    if opts.frames < 30:
        parser.error('collect at least 30 frames')
    os.environ['ROS_AUTOMATIC_DISCOVERY_RANGE'] = 'LOCALHOST'
    os.environ.setdefault('ROS_DOMAIN_ID', '104')
    rclpy.init(args=[])
    node = rclpy.create_node('check_arm_stream')
    counts = Counter()
    stamps, arrivals, latency, computation = [], [], [], []
    image_stamps, marker_stamps = set(), set()
    stats = {}
    errors = []

    def dashboard_log(msg):
        if msg.name == f'{PKG}_dashboard' and msg.msg == '已显示彩色标注与深度图':
            counts['dashboard_ready'] += 1

    def detections(msg):
        payload = json.loads(msg.data)
        if payload['frame_id'] != 'synthetic_color_optical_frame':
            errors.append('unexpected frame_id')
        stamp = payload['stamp']['sec'] * 10**9 + payload['stamp']['nanosec']
        counts['detections'] += 1
        if counts['detections'] <= 10 or len(stamps) >= opts.frames:
            return  # allow for participant discovery and the first OpenCV allocation
        stamps.append(stamp)
        arrivals.append(time.monotonic())
        latency.append((node.get_clock().now().nanoseconds - stamp) / 1e6)
        stats.update(payload['stats'])
        computation.append(stats['total_ms'])
        if stats.get('matrix_status') != 'ok' or stats.get('matrix_frame') != 'sim_base':
            errors.append(f'bad ground projection {stats}')
        kinds = [obj['stack']['type'] or obj['color'] for obj in payload['objects']]
        if sorted(kinds) != ['blue-tower', 'mixed', 'red']:
            errors.append(f'bad objects {kinds}')

    def matrix(msg):
        counts['matrix'] += 1
        if sorted(msg.data[::3]) != [1., 3., 25.]:
            errors.append(f'bad matrix {msg.data}')
            return
        if list(msg.data[1::3]) != sorted(msg.data[1::3]):
            errors.append('matrix not ordered by horizontal distance')
        for code, distance, angle in np.asarray(msg.data).reshape(-1, 3):
            y = {1: .52, 3: -.50, 25: 0.}[code]
            if not np.allclose([distance, angle], [np.hypot(1.95, y), np.arctan2(y, 1.95)], atol=.02):
                errors.append(f'incorrect J1 coordinates {code}, {distance}, {angle}')

    def annotated(msg):
        counts['image'] += 1
        if (msg.width, msg.height, msg.encoding) != (640, 480, 'bgr8'):
            errors.append('bad image')
        image_stamps.add(msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec)

    def markers(msg):
        counts['markers'] += 1
        if len(msg.markers) != 7:
            errors.append('bad markers')
        s = msg.markers[0].header.stamp
        marker_stamps.add(s.sec * 10**9 + s.nanosec)

    if opts.dashboard:
        node.create_subscription(Log, '/rosout', dashboard_log, 10)
    node.create_subscription(String, f'/{PKG}/detections', detections, 10)
    node.create_subscription(Float64MultiArray, f'/{PKG}/object_matrix', matrix, 10)
    node.create_subscription(Image, f'/{PKG}/annotated_image', annotated, 1)
    node.create_subscription(MarkerArray, f'/{PKG}/markers', markers, 10)
    command = ['ros2', 'launch', PKG, 'cube_and_tower.launch.py', 'source:=synthetic']
    if not opts.dashboard:
        command.append('dashboard:=false')
    process = subprocess.Popen(command, start_new_session=True)
    try:
        deadline = time.monotonic() + 18 + opts.frames / 25
        while time.monotonic() < deadline and len(stamps) < opts.frames and process.poll() is None:
            rclpy.spin_once(node, timeout_sec=0.1)
        # The overlay and markers for the last frame are published after the JSON.
        drain_until = time.monotonic() + 0.15
        while (stamps and (stamps[-1] not in marker_stamps or stamps[-1] not in image_stamps)
               and time.monotonic() < drain_until):
            rclpy.spin_once(node, timeout_sec=0.05)
        if (f'{PKG}_dashboard' in node.get_node_names()) != opts.dashboard:
            errors.append('unexpected ARM dashboard state')
        if opts.dashboard and not counts['dashboard_ready']:
            errors.append('no confirmed dashboard rendering of RGB overlay and depth')
        subscribers = node.get_subscriptions_info_by_topic(f'/{PKG}/annotated_image')
        if any(sub.node_name == f'{PKG}_dashboard' for sub in subscribers):
            errors.append('dashboard requested detection-side image rendering')
    finally:
        if process.poll() is None:
            process.send_signal(signal.SIGINT)
            try:
                process.wait(timeout=8)
            except subprocess.TimeoutExpired:
                os.killpg(process.pid, signal.SIGTERM)
                process.wait(timeout=4)
        node.destroy_node()
        rclpy.try_shutdown()
    print(f'ROS messages including warm-up: {dict(counts)}')
    if len(stamps) < opts.frames:
        raise SystemExit(f'Incomplete run: {len(stamps)}/{opts.frames} frames')
    hz = (len(stamps) - 1) / (arrivals[-1] - arrivals[0])
    matched = len(set(stamps) & image_stamps & marker_stamps)
    print(f'{len(stamps)} frames, {hz:.2f} Hz, paired overlays + markers={matched}, '
          f'core p50={np.median(computation):.2f} ms, p95={np.percentile(computation, 95):.2f} ms, '
          f'publisher stamp to JSON subscriber p50={np.median(latency):.2f} ms, '
          f'p95={np.percentile(latency, 95):.2f} ms')
    print(f'last stats: {stats}')
    if (errors or hz < 29 or np.percentile(latency, 95) > 1000/30 or
            matched < 0.95 * len(stamps) or counts['matrix'] < 0.95 * len(stamps) or
            not np.all(np.diff(stamps) > 0)):
        raise SystemExit(f'Stream check failed ({len(errors)} message errors): {errors[:3]}')


if __name__ == '__main__':
    main()
