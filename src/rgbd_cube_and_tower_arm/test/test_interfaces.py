import json
from types import SimpleNamespace

import numpy as np
import pytest
from std_msgs.msg import Header

from rgbd_cube_and_tower_arm.camera import Camera, depth_meters
from rgbd_cube_and_tower_arm.config import load
from rgbd_cube_and_tower_arm.detector import Detector
from rgbd_cube_and_tower_arm.latest import LatestFrame
from rgbd_cube_and_tower_arm.outputs import annotate, detections_message, markers, object_matrix
from rgbd_cube_and_tower_arm.projection import ground_rows
from rgbd_cube_and_tower_arm.synthetic import base_pose, render, scene


def test_overload_keeps_newest_stamp_and_close_unblocks_take():
    mailbox = LatestFrame()
    for i in range(1000):
        mailbox.put(i, f'frame {i}')
    mailbox.put(999, 'duplicate')
    mailbox.put(997, 'late')
    _, stamp, value = mailbox.take()
    assert (stamp, value) == (999, 'frame 999')
    assert mailbox.overwritten == 999 and mailbox.out_of_order == 2
    mailbox.put(2_000_000_000, 'last')
    mailbox.put(0, 'replay')
    assert mailbox.take()[2] == 'replay'
    mailbox.close()
    assert mailbox.take() is None


@pytest.mark.parametrize('enc, fmt, raw', [
    ('16UC1', 'u2', 1250), ('mono16', 'u2', 1250), ('32FC1', 'f4', 1.25)])
@pytest.mark.parametrize('endian', ['>', '<'])
def test_depth_units_padding_endian(enc, fmt, raw, endian):
    data = np.array([[raw, 0, 42], [0, raw, 42]], dtype=endian+fmt)
    msg = SimpleNamespace(encoding=enc, width=2, height=2, is_bigendian=endian == '>',
                          data=data.tobytes(), step=data.strides[0])
    np.testing.assert_allclose(depth_meters(msg), [[1.25, 0.], [0., 1.25]])
    if fmt == 'u2':
        assert depth_meters(msg, 0.002)[0, 0] == pytest.approx(2.50)
    msg.data = msg.data[:-1]
    with pytest.raises(ValueError):
        depth_meters(msg)


def test_camera_info_scaling_and_validation():
    msg = SimpleNamespace(width=640, height=480, k=[500., 0., 320., 0., 510., 240.], p=[0.]*12)
    assert Camera.from_info(msg).scaled(320, 240).roi() == (250, 255, 160, 120)
    msg.p[0], msg.p[5] = 504., 516.
    assert Camera.from_info(msg).fx == 504.
    with pytest.raises(ValueError):
        Camera(fy=np.nan)


def test_legacy_json_keys_and_invalid_config(tmp_path):
    path = tmp_path / 'custom.json'
    path.write_text('{"_comment": "test", "sync_slop_s": 0.008, "red_cube_size_m": 0.35}')
    assert load(path)['sync_slop_s'] == 0.008
    for params in ({'support_stride': 0}, {'random_seed': -1}, {'depth_max_m': 0.01},
                   {'detection_mode': 'color'}, {'unknown': 0}, {'red_hue_ranges': [1]},
                   {'object_min_height_m': float('nan')}, {'sync_slop_s': False}):
        with pytest.raises(ValueError):
            load(**params)


def test_json_matrix_markers_and_image():
    rgb, depth = render(scene('red', -0.52) + scene('blue-tower') + scene('mixed', 0.5))
    camera, core = Camera(), Detector()
    objects = core.detect(rgb, depth, camera)
    header = Header(frame_id='camera_optical_frame')
    header.stamp.sec = 3
    payload = json.loads(detections_message(header, camera, objects, core.last_status, core.last_stats).data)
    assert payload['stamp'] == {'sec': 3, 'nanosec': 0}
    assert payload['counts']['total'] == 3
    assert sorted(obj['stack']['type'] for obj in payload['objects']) == ['', '', 'blue-tower']
    rows, status = ground_rows(objects[::-1], core.last_supports, base_pose(0), core.cfg)
    assert status == 'ok'
    msg = object_matrix(rows)
    assert [d.size for d in msg.layout.dim] == [3, 3]
    assert sorted(msg.data[::3]) == [1., 3., 25.]
    assert list(msg.data[1::3]) == sorted(msg.data[1::3])
    np.testing.assert_allclose(msg.data[1::3], np.hypot(1.95, [0., .5, .52]), atol=.015)
    degrees, _ = ground_rows(objects, core.last_supports, base_pose(0),
                             dict(core.cfg, angle_in_degrees=True))
    np.testing.assert_allclose(object_matrix(degrees).data[2::3], np.degrees(msg.data[2::3]))
    assert len(markers(header, objects).markers) == 7
    assert annotate(rgb, objects, 'ok', 10.).shape == rgb.shape
    assert len(markers(header, []).markers) == 1
    assert [d.size for d in object_matrix([]).layout.dim] == [0, 3]


def test_timestamp_pairing_and_camera_snapshot():
    from message_filters import ApproximateTimeSynchronizer, SimpleFilter
    from sensor_msgs.msg import Image

    from rgbd_cube_and_tower_arm.cube_and_tower import RealtimeNode

    # Exercise the real message_filters matching and callbacks without a DDS graph.
    cfg = load()
    color, depth = SimpleFilter(), SimpleFilter()
    sync = ApproximateTimeSynchronizer([color, depth], cfg['sync_queue'], cfg['sync_slop_s'])
    target = SimpleNamespace(camera=Camera(), mailbox=LatestFrame())
    sync.registerCallback(lambda rgb, z: RealtimeNode._pair(target, rgb, z))

    def frame(ms):
        msg = Image()
        msg.header.stamp.nanosec = ms * 1_000_000
        return msg

    color.signalMessage(frame(10))
    depth.signalMessage(frame(30))  # 20 ms apart, beyond the configured 12 ms
    color.signalMessage(frame(34))
    target.camera = Camera(fx=555.)
    _, stamp, (rgb, z, camera) = target.mailbox.take()
    assert stamp == rgb.header.stamp.nanosec == 34_000_000
    assert z.header.stamp.nanosec == 30_000_000
    assert camera.fx == 520.0
    assert target.mailbox.overwritten == 0


def test_deadline_before_and_after_detection(monkeypatch):
    from rgbd_cube_and_tower_arm import cube_and_tower as node

    # Up to decoding is allowed for the first frame, but a slow detector must not
    # publish. A second frame that has already expired must skip decoding entirely.
    clock = iter([0, 1, 110_000_000, 120_000_000])
    monkeypatch.setattr(node, 'monotonic_ns', lambda: next(clock))
    rgb, depth = render([])
    calls = []
    target = SimpleNamespace(max_age_ns=100_000_000, expired=0, cfg=load(),
                             bridge=SimpleNamespace(imgmsg_to_cv2=lambda *a, **kw: rgb),
                             core=SimpleNamespace(detect=lambda *a: calls.append('detect')))
    target._stale = lambda start: node.RealtimeNode._stale(target, start)
    msg = SimpleNamespace(width=640, height=480, encoding='rgb8')
    z = SimpleNamespace(width=640, height=480, encoding='32FC1', step=2560,
                        is_bigendian=False, data=depth.tobytes())
    for _ in range(2):
        node.RealtimeNode._process(target, 0, 0, (msg, z, Camera()))
    assert target.expired == 2
    assert calls == ['detect']
