"""Match camera poses and compute polar coordinates on the observed ground."""

from collections import deque
import math
from threading import Lock

import numpy as np


class PoseBuffer:
    """Bounded history shared by the pose callback and the image worker."""

    def __init__(self, base_frame, camera_frame, tolerance_s):
        self.base = base_frame
        self.camera = camera_frame
        self.limit_ns = round(tolerance_s * 1e9)
        self.samples = deque(maxlen=64)
        self.lock = Lock()

    def add(self, msg):
        stamp = msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec
        if stamp <= 0 or msg.header.frame_id != self.base or msg.child_frame_id != self.camera:
            return
        t, q = msg.transform.translation, msg.transform.rotation
        x, y, z, w = q.x, q.y, q.z, q.w
        if not math.isclose(math.hypot(x, y, z, w), 1., abs_tol=1e-5):
            return
        translation = np.array([t.x, t.y, t.z])
        if not np.isfinite(translation).all():
            return
        rotation = np.array([
            [1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w)],
            [2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w)],
            [2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y)]])
        with self.lock:
            if self.samples and stamp < self.samples[-1][0] - 10**9:
                self.samples.clear()
            self.samples.append((stamp, (rotation, translation)))

    def match(self, stamp, frame):
        if frame != self.camera:
            return None, 'frame_mismatch', None
        if stamp <= 0:
            return None, 'invalid_stamp', None
        with self.lock:
            if not self.samples:
                return None, 'no_pose', None
            ts, pose = min(self.samples, key=lambda s: abs(s[0] - stamp))
        delta = ts - stamp
        if abs(delta) > self.limit_ns:
            return None, 'pose_out_of_sync', delta / 1e6
        return pose, 'ok', delta / 1e6


def ground_rows(objects, supports, pose, config):
    """Project onto the plane through the J1 intersection, returning metres and bearing."""
    rotation, translation = pose
    minimum_z = math.cos(math.radians(config['ground_tilt_deg']))
    ground = None
    for plane in supports:
        # n_camera . p_camera = d becomes n_base . p_base = d + n_base . t.
        n = rotation @ plane[:3]
        if n[2] < minimum_z:
            continue
        intercept = float((plane[3] + n @ translation) / n[2])
        if abs(intercept) > config['ground_tolerance_m']:
            continue
        if ground is None or abs(intercept) < abs(ground[0]):
            ground = intercept, n
    if ground is None:
        return [], 'no_ground'

    z0, normal = ground
    normal = normal / np.linalg.norm(normal)
    # Dotting with these orthogonal tangents removes the object's height.
    x_axis = np.array([1., 0., 0.]) - normal[0] * normal
    x_axis /= np.linalg.norm(x_axis)
    y_axis = np.cross(normal, x_axis)
    origin_delta = translation - np.array([0., 0., z0])
    rows = []
    for obj in objects:
        offset = rotation @ obj.centroid + origin_delta
        x, y = float(x_axis @ offset), float(y_axis @ offset)
        radius = math.hypot(x, y)
        angle = math.atan2(y, x) if radius > 1e-9 else 0.
        rows.append((float(obj.code), radius, math.degrees(angle) if config['angle_in_degrees'] else angle))
    rows.sort(key=lambda row: row[1])
    return rows, 'ok' if rows else 'no_objects'
