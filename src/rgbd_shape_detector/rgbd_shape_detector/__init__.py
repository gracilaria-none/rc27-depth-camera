"""RGB-D 红/蓝物体 + 正方体/球体识别（含红蓝双色正方体）。

主要模块
--------
* :mod:`detection`           数据结构
* :mod:`geometry`            内参、深度图转点云
* :mod:`color_segmenter`     HSV 红蓝分割
* :mod:`shape_classifier`    平面/多面片/球拟合 -> cube / sphere
* :mod:`detector_core`       完整检测流程
* :mod:`detector_node`       ROS 2 节点
* :mod:`render`              合成场景渲染（测试 / 仿真）
* :mod:`scene_simulator`     仿真节点
* :mod:`benchmark_synthetic` 合成场景批测
"""

__version__ = '0.1.0'
