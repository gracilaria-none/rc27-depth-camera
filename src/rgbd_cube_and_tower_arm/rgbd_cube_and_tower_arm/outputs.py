"""与原包的 JSON、N×3 物体矩阵、标注图和 RViz 话题保持一致。"""

from dataclasses import asdict
import json

import cv2
import numpy as np
from std_msgs.msg import Float64MultiArray, MultiArrayDimension, String
from visualization_msgs.msg import Marker, MarkerArray

BGR = {'red': (40, 40, 235), 'blue': (235, 90, 40), 'mixed': (210, 60, 190)}


def detections_message(header, camera, objects, status, stats):
    counts = {'total': len(objects), 'cube': len(objects), 'sphere': 0, 'unknown_shape': 0}
    counts.update({color: sum(obj.color == color for obj in objects) for color in BGR})
    payload = {
        'stamp': {'sec': header.stamp.sec, 'nanosec': header.stamp.nanosec},
        'frame_id': header.frame_id, 'intrinsics': asdict(camera),
        'image': {'width': camera.width, 'height': camera.height}, 'counts': counts,
        'status': status, 'stats': stats, 'objects': [asdict(obj) for obj in objects],
    }
    return String(data=json.dumps(payload, ensure_ascii=False, allow_nan=False, separators=(',', ':')))


def object_matrix(rows):
    msg = Float64MultiArray()
    msg.layout.dim = [MultiArrayDimension(label='objects', size=len(rows), stride=3*len(rows)),
                      MultiArrayDimension(label='features', size=3, stride=3)]
    msg.data = [value for row in rows for value in row]
    return msg


def _label(obj):
    kind = obj.stack['type'] or f'{obj.color} cube'
    return f'#{obj.id} {kind} {obj.distance_m:.2f}m'


def annotate(rgb, objects, status, ms):
    image = cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR)
    for obj in objects:
        x, y, w, h = obj.bbox
        color = BGR[obj.color]
        cv2.rectangle(image, (x, y), (x + w - 1, y + h - 1), (245, 245, 245), 2)
        cv2.drawMarker(image, tuple(map(round, obj.centroid_px)), (240, 240, 240), cv2.MARKER_CROSS, 13, 2)
        label = _label(obj)
        width = cv2.getTextSize(label, 0, 0.46, 1)[0][0] + 16
        left = max(0, min(x + (w-width)//2, image.shape[1] - width))
        bottom = max(y-2, 46)
        cv2.rectangle(image, (left, bottom-21), (left+width, bottom), (28, 25, 22), -1)
        cv2.rectangle(image, (left, bottom-21), (left+4, bottom), color, -1)
        cv2.putText(image, label, (left+9, bottom-6), 0, 0.46, (250, 250, 250), 1, cv2.LINE_AA)
    cv2.rectangle(image, (0, 0), (image.shape[1]-1, 22), (27, 22, 20), -1)
    cv2.putText(image, f'{status} | {len(objects)} objects | {ms:.1f} ms', (7, 16),
                0, 0.48, (245, 245, 245), 1, cv2.LINE_AA)
    return image


def markers(header, objects):
    result = MarkerArray(markers=[Marker(header=header, action=Marker.DELETEALL)])
    for obj in objects:
        box = Marker(header=header, ns='rgbd_cube_and_tower_arm', id=10+2*obj.id, type=Marker.CUBE)
        box.pose.orientation.w = 1.0
        box.pose.position.x, box.pose.position.y, box.pose.position.z = obj.centroid
        box.scale.x, box.scale.y, box.scale.z = (max(0.01, float(v)) for v in obj.extent)
        b, g, r = BGR[obj.color]
        box.color.r, box.color.g, box.color.b, box.color.a = r/255, g/255, b/255, 0.65
        box.lifetime.nanosec = 250000000
        text = Marker(header=header, ns='labels', id=box.id+1, type=Marker.TEXT_VIEW_FACING)
        text.pose.orientation.w = 1.0
        text.pose.position.x, text.pose.position.y, text.pose.position.z = obj.centroid
        text.pose.position.y -= box.scale.y/2 + 0.04
        text.scale.z = 0.05
        text.color.r = text.color.g = text.color.b = text.color.a = 1.0
        text.lifetime = box.lifetime
        text.text = _label(obj)
        result.markers.extend([box, text])
    return result
