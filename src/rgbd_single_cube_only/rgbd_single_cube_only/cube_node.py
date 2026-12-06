"""只识别三类规定立方体的节点：复用 rgbd_shape_detector 的完整流程。"""

from typing import List, Optional

from rgbd_shape_detector.detection import Detection
from rgbd_shape_detector.detector_node import RgbdShapeDetector
from rgbd_shape_detector.detector_node import main as detector_main

from .cube_filter import filter_cube_only


class CubeOnlyDetector(RgbdShapeDetector):
    """在父类流程的发布前，只保留红/蓝/混色三种规定立方体。"""

    NODE_NAME = 'rgbd_cube_only'

    def __init__(self, **kwargs) -> None:
        super().__init__(node_name=self.NODE_NAME, **kwargs)

    def _filter_detections(self, detections: List[Detection]) -> List[Detection]:
        kept = filter_cube_only(detections)
        if len(kept) != len(detections):
            self.get_logger().info(
                f'严格过滤：{len(detections)} -> {len(kept)}'
                '（只保留红/蓝/混色规定立方体）',
                throttle_duration_sec=5.0)
        return kept


def main(args: Optional[List[str]] = None) -> int:
    return detector_main(args, node_cls=CubeOnlyDetector)
