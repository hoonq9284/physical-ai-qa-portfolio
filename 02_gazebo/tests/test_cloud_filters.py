"""원본 측정점 보존, 필터별 경계값, 같은 프레임의 전후 비교를 확인한다."""
import os
import unittest

import numpy as np
from PyQt5.QtWidgets import QApplication

from services.cloud_filters import height_mask, radius_mask, voxel_grid
from services.cloud_view import CloudPanel
from services.point_cloud import PointCloud, SIDE, TOP


class CloudFilterTest(unittest.TestCase):
    def test_height_boundaries(self):
        """높이 범위는 양 끝을 포함한다. 범위 밖에 점만 있으면 빈 결과가 맞다."""
        points = np.zeros((4, 3))
        points[:, 2] = [57.99, 58, 62, 62.01]
        np.testing.assert_array_equal(height_mask(points, 58, 62), [False, True, True, False])
        self.assertFalse(height_mask(points, -2, 2).any())

    def test_voxel_centroid_and_color(self):
        """음수 칸과 양수 칸을 나누고 각 칸은 점의 평균 좌표와 다수 영역 색상을 사용한다."""
        points = np.array([[-1, 0, 0], [1, 0, 1], [2, 0, 1], [3, 0, 4], [5, 0, 2]])
        positions, labels = voxel_grid(points, np.array([SIDE, TOP, TOP, SIDE, TOP]), 5)
        np.testing.assert_allclose(positions, [[-1, 0, 0], [2, 0, 2], [5, 0, 2]])
        np.testing.assert_array_equal(labels, [SIDE, TOP, TOP])

    def test_radius_boundary(self):
        """반경 경계에 놓인 이웃은 포함하고 자신은 이웃 수에서 뺀다."""
        points = np.array([[0, 0, 0], [3, 0, 0], [0, 3, 0], [0, 0, -3]])
        np.testing.assert_array_equal(radius_mask(points, 3, 3), [True, False, False, False])

    def test_radius_matches_all_pairs(self):
        """작은 점군에서는 모든 점 쌍의 거리를 계산해 공간 분할 결과와 비교한다."""
        points = np.random.default_rng(7).integers(-8, 9, size=(120, 3)).astype(float)
        points[0:4] = points[5]
        distances = np.linalg.norm(points[:, None] - points[None, :], axis=2)
        for radius in (3, 4, 6):
            expected = (distances <= radius).sum(axis=1) - 1 >= 3
            np.testing.assert_array_equal(radius_mask(points, radius, 3), expected)

    def test_regular_surface_corners(self):
        """정상적인 격자에서도 반경이 작으면 모서리 네 점이 제거될 수 있다."""
        points = np.array([(x*2.345, y*2.345, 60) for x in range(17) for y in range(26)])
        np.testing.assert_array_equal(np.flatnonzero(~radius_mask(points, 3, 3)), [0, 25, 416, 441])
        self.assertTrue(radius_mask(points, 4, 3).all())

    def test_same_frame_and_reset(self):
        """필터 전환은 누적되지 않고 원본 보기, 실시간 복귀 때 이전 값이 섞이지 않는다."""
        os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
        self.application = QApplication.instance() or QApplication([])
        panel = CloudPanel()
        self.addCleanup(panel.close)
        self.addCleanup(panel.canvas.close)
        points = np.array([[0, 0, 60], [2, 0, 60], [2, 0, 30]], dtype=np.float32)
        original = points.copy()
        frame = PointCloud(3, points, np.array([TOP, TOP, SIDE]), "")
        panel.display(frame)
        panel.filters.button(1).click()
        self.assertEqual(len(panel.canvas.points), 2)
        panel.original.click()
        np.testing.assert_array_equal(panel.canvas.points, original)
        panel.filters.button(2).click()
        self.assertEqual(len(panel.canvas.points), 2)
        panel.filters.button(3).click()
        self.assertEqual(len(panel.canvas.points), 0)
        panel.receive(panel.subscription_id, object())
        panel.refresh()
        self.assertIs(panel.canvas.frame, frame)
        np.testing.assert_array_equal(frame.positions, original)
        panel.filters.button(0).click()
        self.assertIsNone(panel.pending)
        self.assertIsNone(panel.canvas.frame)
