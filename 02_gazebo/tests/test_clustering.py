"""검사 영역 선택, 3차원 거리 연결, 동일 프레임 비교 및 실시간 복귀 검증."""
import os
import unittest

import numpy as np
from PyQt5.QtWidgets import QApplication

from services.cloud_view import CLUSTER_MODE, MODES, CloudPanel
from services.clustering import euclidean_clusters, inspection_surface
from services.point_cloud import INSPECTION, TABLE, TOP, PointCloud


class ClusteringTest(unittest.TestCase):
    def test_inspection_bounds(self):
        """높이와 작업 구역의 양 끝은 포함하되 작업대, 이송 부품, 구역 밖 점은 제외한다."""
        positions = np.array([[650, -160, 28], [760, 40, 32], [705, 0, 0], [492, 133, 60],
                              [649, 0, 30], [705, 41, 30], [705, 0, 27.99], [705, 0, 32.01]])
        np.testing.assert_array_equal(np.flatnonzero(inspection_surface(positions)), [0, 1])

    def test_chain_and_boundary(self):
        """A-B와 B-C는 정확히 5mm다. 양 끝이 10mm 떨어져도 B를 통해 연결된다."""
        points = np.array([[0, 0, 28], [8, 0, 34], [4, 0, 31]])
        self.assertEqual(len(euclidean_clusters(points, 4.999)), 3)
        self.assertEqual(len(euclidean_clusters(points, 5)), 1)
        # 높이 차이를 무시하고 평면에서만 계산하면 4mm에서도 잘못 합쳐진다.
        self.assertEqual(len(euclidean_clusters(points, 4)), 3)

    def test_separation_by_gap(self):
        """간격이 12mm, 32mm인 세 줄을 섞어 입력해도 모든 점이 정확히 한 번씩 분류된다."""
        points = np.array([[705, center+offset, 30] for center in (2, -50, -122)
                           for offset in range(-20, 21, 2)])
        np.random.default_rng(42).shuffle(points)
        original = points.copy()
        for distance, sizes in [(5, [21, 21, 21]), (20, [42, 21]), (40, [63])]:
            with self.subTest(distance=distance):
                groups = euclidean_clusters(points, distance)
                self.assertEqual(list(map(len, groups)), sizes)
                np.testing.assert_array_equal(np.sort(np.concatenate(groups)), np.arange(len(points)))
                self.assertTrue(np.all(points[groups[0], 1] >= {5: -18, 20: -70, 40: -142}[distance]))
        np.testing.assert_array_equal(points, original)

    def test_empty_and_isolated(self):
        """입력이 비어 있으면 묶음은 0개다. 고립점과 중복점도 임의로 버리지 않는다."""
        self.assertEqual(euclidean_clusters(np.empty((0, 3)), 5), [])
        points = np.array([[0, 0, 30], [0, 0, 30], [0, -25, 30]])
        self.assertEqual(list(map(len, euclidean_clusters(points, 5))), [2, 1])
        for invalid in (0, -1, float("inf"), float("nan")):
            with self.assertRaises(ValueError):
                euclidean_clusters(points, invalid)


class ClusteringViewTest(unittest.TestCase):
    def setUp(self):
        os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
        self.application = QApplication.instance() or QApplication([])
        self.panel = CloudPanel()
        self.addCleanup(self.panel.close)
        self.addCleanup(self.panel.canvas.close)
        self.cluster_button = self.panel.buttons.button(MODES.index(CLUSTER_MODE))

    def test_frozen_comparison(self):
        """일반 필터에서 전환해도 원본 검사 구역만 사용하고 실시간 복귀 시 고정 프레임을 버린다."""
        panel = self.panel
        points = np.array([[705, y, 30] for y in (0, -12, -44)] + [[492, 133, 60], [705, 0, 0]])
        frame = PointCloud(5, points, np.array([INSPECTION]*3 + [TOP, TABLE]), "")
        panel.display(frame)
        panel.filters.button(1).click()
        self.cluster_button.click()
        self.assertEqual(panel.canvas.elevation, 90)
        for index, expected in enumerate((3, 2, 1)):
            panel.presets.button(index).click()
            self.assertIs(panel.canvas.frame, frame)
            self.assertEqual(len(panel.canvas.groups), expected)
            self.assertEqual(len(panel.canvas.points), 3)
            self.assertIn(f"검출 {expected}묶음", panel.summary.text())
            panel.original.click()
            self.assertEqual(panel.canvas.groups, [])
            self.assertEqual(len(np.unique(panel.canvas.colors)), 1)
        panel.buttons.button(0).click()
        self.assertIsNone(panel.canvas.frame)
        self.assertFalse(panel.original.isChecked())
        self.assertEqual(panel.filter_index, 0)
        panel.display(frame)
        self.assertEqual(len(panel.canvas.points), 5)

    def test_missing_inspection_surface(self):
        """카메라 프레임이 없으면 진입을 막고 검사점이 없으면 정상 검출로 표시하지 않는다."""
        self.assertFalse(self.cluster_button.isEnabled())
        self.panel.display(PointCloud(1, np.array([[492, 133, 60]]), np.array([TOP]), ""))
        self.cluster_button.click()
        self.assertIn("수신 없음", self.panel.summary.text())
        self.assertFalse(self.panel.group_details.text())
