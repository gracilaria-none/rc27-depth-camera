"""只识别三类规定立方体的节点：完整流程都在本包内，不依赖其他包。"""

from typing import List, Optional

from .detection import Detection
from .detector_node import RgbdShapeDetector
from .detector_node import main as detector_main

from .cube_filter import filter_cube_only


class CubeOnlyDetector(RgbdShapeDetector):
    """在父类流程的发布前，只保留红/蓝/混色三种规定立方体。"""

    NODE_NAME = 'rgbd_cube_and_tower'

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
