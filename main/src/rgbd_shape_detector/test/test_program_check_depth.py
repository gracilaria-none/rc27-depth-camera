"""Regression case for direction-dependent trimming at a depth boundary."""

import numpy as np

from rgbd_shape_detector.detector_core import DetectorCore


def test_depth_discontinuity_trims_both_adjacent_pixels():
    grid = np.zeros((1, 6, 3), dtype=np.float32)
    grid[0, :, 2] = [1, 1, 1, 2, 2, 2]
    foreground = np.ones((1, 6), dtype=bool)

    trimmed = DetectorCore._split_by_jump(foreground, grid, jump_m=0.02)

    np.testing.assert_array_equal(trimmed, [[True, True, False, False, True, True]])
