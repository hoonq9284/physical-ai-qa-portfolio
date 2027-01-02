"""윗면 회전 검증. 실제 시뮬레이터에 연결하지 않고 센서 점군과 자세 메시지를 구성한다."""
import os
import unittest
from unittest.mock import Mock, patch
from xml.etree import ElementTree

import numpy as np
from gz.msgs10.boolean_pb2 import Boolean
from gz.msgs10.pointcloud_packed_pb2 import PointCloudPacked
from gz.msgs10.pose_v_pb2 import Pose_V
from gz.msgs10.scene_pb2 import Scene
from PyQt5.QtWidgets import QApplication, QTabWidget, QWidget

from automation.rotation import (DEFAULT_SIZES, PartSize, assess_direction, direction_error,
                                 measure_inspection_parts, measure_surface_boxes, rotation_centers)
from services.rotation_capture import (DEFAULT_CENTERS, ROTATION_CENTERS, SET_POSES, RotationCapture,
                                       confirmed_angles, prepare_models, sample_description, set_parts)
from services.rotation_view import RotationPanel


def rectangle(angle, center=(705, 2)):
    """실제 센서의 픽셀 간격 오차를 제외하고, 정확한 60 × 40mm 점 배열을 회전한다."""
    points = np.array([(x, y) for x in np.linspace(-30, 30, 25)
                       for y in np.linspace(-20, 20, 17)])
    cosine, sine = np.cos(np.radians(angle)), np.sin(np.radians(angle))
    rotated = points @ np.array([[cosine, sine], [-sine, cosine]]) + center
    return np.column_stack((rotated, np.full(len(points), 30.0)))


def pixel_points(size, center, angle):
    # 카메라의 주점(160,120), 초점거리로 각 픽셀 중심을 해당 높이의 평면에 투영한다.
    scale = (900-size.height) * (2*np.tan(0.84/2)) / 320
    horizontal = 640 - (np.arange(240) + 0.5 - 120)*scale
    lateral = -60 - (np.arange(320) + 0.5 - 160)*scale
    # 최대 크기 100 × 80 mm 부품의 반대각선 길이가 약 64 mm이므로 인접 픽셀만 검사한다.
    x, y = np.meshgrid(horizontal[np.abs(horizontal-center[0]) <= 65],
                       lateral[np.abs(lateral-center[1]) <= 65])
    cosine, sine = np.cos(np.radians(angle)), np.sin(np.radians(angle))
    along = (x-center[0])*cosine + (y-center[1])*sine
    across = (y-center[1])*cosine - (x-center[0])*sine
    inside = (np.abs(along) <= size.length/2) & (np.abs(across) <= size.width/2)
    return np.column_stack((x[inside], y[inside], np.full(inside.sum(), size.height)))


def model_message(angles):
    node = Mock()
    node.request.return_value = (True, Boolean(data=True))
    set_parts(node, ROTATION_CENTERS, angles)
    return node.request.call_args.args[1]


class GeometryTest(unittest.TestCase):
    def test_projected_small_parts(self):
        """같은 172°라도 픽셀 격자에 걸리는 위치에 따라 C만 0°로 추정된다. 8° 오차를 숨기지 않는다."""
        sizes = (PartSize(30, 15, 10),) * 3
        centers = rotation_centers(sizes)
        points = np.vstack([pixel_points(size, center, 172) for size, center in zip(sizes, centers)])
        results = measure_inspection_parts(points, centers, sizes)
        decisions = [assess_direction(measurement, 172) for measurement in results]
        self.assertEqual([verdict for _, verdict in decisions], ["PASS", "PASS", "보류"])
        self.assertAlmostEqual(decisions[2][0], 8)

    def test_resolution_does_not_relax_pass_limit(self):
        """3°는 통과, 3° 초과는 짧은 변이 아닌 긴 변의 관측 길이에 따라 보류 또는 실패한다."""
        small = measure_surface_boxes(pixel_points(PartSize(30, 15, 10), (705, 2), 0))
        large = measure_surface_boxes(pixel_points(PartSize(100, 80, 50), (705, 2), 0))
        self.assertEqual(assess_direction(small, 3), (3, "PASS"))
        self.assertEqual(assess_direction(small, 3.001)[1], "보류")
        self.assertEqual(assess_direction(large, 3.001)[1], "FAIL")
        self.assertEqual(assess_direction(small, 15), (15, "FAIL"))

    def test_each_degree(self):
        """0~360°의 모든 정수 각도에서 중심과 실제 변 길이, 긴 변 방향을 검증한다."""
        for angle in range(361):
            result = measure_surface_boxes(rectangle(angle))
            with self.subTest(angle=angle):
                np.testing.assert_allclose(result.center, [705, 2, 30], atol=1e-7)
                np.testing.assert_allclose([result.length, result.width], [60, 40], atol=1e-7)
                self.assertLess(direction_error(result.yaw, angle), 1e-7)

    def test_diagonal_is_not_width(self):
        """45°는 고정 축 중 짧은 값을 폭으로 쓰는 구현을 걸러내는 사례다."""
        result = measure_surface_boxes(rectangle(45))
        np.testing.assert_allclose(result.spans, [100/np.sqrt(2)]*2)
        self.assertAlmostEqual(result.width, 40)

    def test_half_turn_symmetry(self):
        """긴 변의 양쪽 끝은 구분하지 않는다. 180° 경계 양쪽에서도 짧은 각도로 비교한다."""
        for measured, reference, expected in [(0, 180, 0), (90, 270, 0), (179, 1, 2),
                                               (1, 359, 2), (0, 360, 0), (100, 10, 90)]:
            self.assertEqual(direction_error(measured, reference), expected)

    def test_undefined_direction(self):
        """빈 영역과 무효 좌표는 거부하고 정사각형은 치수를 유지한 채 방향만 보류한다."""
        square = [[0, 0, 30], [10, 0, 30], [0, 10, 30], [10, 10, 30]]
        result = measure_surface_boxes(square)
        self.assertIsNone(result.yaw)
        self.assertEqual((result.length, result.width), (10, 10))
        for points in (np.empty((0, 3)), [[1, 1, 30]]*3, [[1, 1, 0], [1, 2, 0], [1, 3, 0]],
                       [[np.nan, 0, 30]]):
            with self.assertRaises(ValueError):
                measure_surface_boxes(points)

    def test_identity_and_occlusion(self):
        """순서를 섞고 바닥 점을 추가해도 A/B/C가 대응한다. 누락·가림·위치 불일치는 보류한다."""
        angles = (0, 45, 90)
        parts = [rectangle(angle, center) for angle, center in zip(angles, ROTATION_CENTERS)]
        points = np.vstack([*parts, [705, 0, 0]])
        np.random.default_rng(1).shuffle(points)
        results = measure_inspection_parts(points, ROTATION_CENTERS)
        for result, angle in zip(results, angles):
            self.assertLess(direction_error(result.yaw, angle), 1e-7)
        for faulty in (parts[1:], [parts[0][:200], *parts[1:]], [parts[0]+[10, 0, 0], *parts[1:]]):
            with self.assertRaises(ValueError):
                measure_inspection_parts(np.vstack(faulty), ROTATION_CENTERS)


class SizeTest(unittest.TestCase):
    def test_spacing_and_limits(self):
        """허용 최댓값의 대각선이 128mm를 넘으므로 중심 간격도 그보다 크게 바뀐다."""
        self.assertEqual(rotation_centers(DEFAULT_SIZES), ((705, 2), (705, -82), (705, -166)))
        centers = rotation_centers((PartSize(100, 80, 50),)*3)
        self.assertEqual(centers[0][1]-centers[1][1], 139)
        for invalid in ((30, 31, 10), (29, 15, 10), (101, 50, 50), (30, 14, 10),
                        (100, 81, 10), (50, 25, 9), (50, 25, 51)):
            with self.assertRaises(ValueError):
                rotation_centers((PartSize(*invalid),)*3)

    def test_dimensions_and_height(self):
        """시각·충돌 형상에 같은 미터 단위 치수를 쓰고 바닥이 작업대에 닿도록 배치한다."""
        sizes = (PartSize(30, 15, 10), PartSize(50, 40, 25), PartSize(100, 80, 50))
        centers = rotation_centers(sizes)
        description = ElementTree.fromstring(sample_description("sample", sizes[1], 0))
        for element in ("visual", "collision"):
            self.assertEqual(description.findtext(f".//{element}/geometry/box/size"), "0.05 0.04 0.025")
        node = Mock()
        node.request.return_value = (True, Boolean(data=True))
        angles, names = (0, 15, 45), ("a", "b", "c")
        self.assertTrue(set_parts(node, centers, angles, sizes, names))
        message = node.request.call_args.args[1]
        np.testing.assert_allclose([p.position.z for p in message.pose[:3]], [0.755, 0.7625, 0.775])
        self.assertIsNotNone(confirmed_angles(message, centers, angles, sizes, names))
        self.assertIsNone(confirmed_angles(message, centers, angles, DEFAULT_SIZES, names))

    def test_resize_and_measure(self):
        """세 높이와 면적이 달라도 구분하고, 실제 측정한 길이가 설정과 다르면 그대로 보고한다."""
        sizes = (PartSize(30, 15, 10), PartSize(60, 60, 25), PartSize(100, 80, 50))
        centers = rotation_centers(sizes)
        samples = []
        for (x, y), size in zip(centers, sizes):
            length = size.length - 2
            samples.extend((a, b, size.height)
                           for a in np.linspace(x-length/2, x+length/2, round(size.length/2.4))
                           for b in np.linspace(y-size.width/2, y+size.width/2, round(size.width/2.4)))
        results = measure_inspection_parts(np.array(samples), centers, sizes)
        self.assertEqual([result.center[2] for result in results], [10, 25, 50])
        self.assertIsNone(results[1].yaw)
        self.assertAlmostEqual(results[2].length, 98)

    def test_cleanup_scope(self):
        """기본값 복원 시 회전 실습이 만든 임시 모델만 지우고 이송 부품과 원본은 보존한다."""
        node, scene = Mock(), Scene()
        temporary = "rotation_sample_" + "a"*32 + "_c"
        for name in ("orange_part", "inspection_left", "rotation_sample_other", temporary):
            scene.model.add(name=name)
        node.request.side_effect = [(True, scene), (True, Boolean(data=True)), (True, Scene())]
        prepare_models(node, DEFAULT_CENTERS, DEFAULT_SIZES)
        removed = [call.args[1].name for call in node.request.call_args_list if "/remove/" in call.args[0]]
        self.assertEqual(removed, [temporary])


class CaptureTest(unittest.TestCase):
    def test_pose_must_match_the_command(self):
        """Gazebo 명령은 절대 방향으로 확인한다. 180° 대칭으로 미반영 명령을 통과시키지 않는다."""
        target = (0, 45, 360)
        message = model_message(target)
        self.assertEqual(len(message.pose), 3)
        self.assertIsNotNone(confirmed_angles(message, ROTATION_CENTERS, target))
        self.assertIsNone(confirmed_angles(message, ROTATION_CENTERS, (180, 45, 360)))
        self.assertIsNone(confirmed_angles(message, DEFAULT_CENTERS, target))
        self.assertIsNone(confirmed_angles(Pose_V(), ROTATION_CENTERS, target))

    def test_wait_for_new_frame(self):
        """직전 프레임, 자세 확인 직후의 프레임, 카메라 이후 자세 미수신, 종료 후 콜백을 배제한다."""
        angles = (0, 45, 90)
        capture = RotationCapture(Mock(), ROTATION_CENTERS, angles)
        poses = model_message(angles)
        poses.header.stamp.sec = 1
        image = PointCloudPacked()
        capture.observe_points(image)
        capture.observe_pose(poses)
        image.header.stamp.sec = 1
        image.header.stamp.nsec = 200000000
        capture.observe_points(image)
        poses.header.stamp.nsec = 250000000
        capture.observe_pose(poses)
        self.assertIsNone(capture.sample())
        image.header.stamp.nsec = 500000000
        capture.observe_points(image)
        self.assertIsNone(capture.sample())
        poses.header.stamp.nsec = 510000000
        capture.observe_pose(poses)
        self.assertIs(capture.sample()[0], image)
        capture.close()
        capture.observe_points(image)
        self.assertIsNone(capture.sample())


class RotationPanelTest(unittest.TestCase):
    def setUp(self):
        os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
        self.application = QApplication.instance() or QApplication([])
        self.panel = RotationPanel()
        self.panel.node = Mock()
        # 탭에 추가할 때 Qt가 패널을 잠시 숨기면 leave()가 기존 노드를 비운다.
        # 이후 배치 복원을 위해 다시 생성하는 노드도 같은 모의 응답을 사용해야 한다.
        self.enterContext(patch("services.rotation_view.GazeboNode", return_value=self.panel.node))
        self.panel.node.request.side_effect = lambda path, *_: (
            True, Scene() if path.endswith("scene/info") else Boolean(data=True))
        self.panel.show()
        self.addCleanup(self.panel.close)
        self.addCleanup(self.panel.canvas.close)

    def test_log_expansion_preserves_measurement(self):
        """부모 영역을 숨기는 로그 확대는 결과를 유지하고 실제 탭 이탈만 기본 배치를 복원한다."""
        window = QWidget()
        self.addCleanup(window.close)
        tabs = QTabWidget(window)
        panel = self.panel
        node = panel.node
        tabs.addTab(panel, "회전 검증")
        self.addCleanup(panel.setParent, None)
        tabs.addTab(QWidget(), "다른 탭")
        window.show()
        panel.needs_restore = True
        panel.angle_cells[0][-1].setText("PASS")
        tabs.hide()
        tabs.show()
        node.request.assert_not_called()
        self.assertEqual(panel.angle_cells[0][-1].text(), "PASS")
        tabs.setCurrentIndex(1)
        poses = [call.args[1] for call in node.request.call_args_list if call.args[0] == SET_POSES]
        self.assertEqual(len(poses), 1)
        self.assertIsNotNone(confirmed_angles(poses[0], DEFAULT_CENTERS, (0, 0, 0)))
        self.assertFalse(panel.needs_restore)
        self.assertEqual(panel.angle_cells[0][-1].text(), "—")

    def test_display_and_restore(self):
        """판정 세 종류와 보류 사유를 표시한다. 이탈 시 세 부품이 기본 배치로 돌아간다."""
        panel = self.panel
        panel.apply.click()
        self.assertFalse(panel.apply.isEnabled())
        points = np.vstack([rectangle(angle, center) for angle, center
                            in zip((3, 49, 98), ROTATION_CENTERS)])
        panel.capture.sample = Mock(return_value=(PointCloudPacked(), (0, 45, 90)))
        with patch("services.rotation_view.base_coordinates", return_value=(points, None, None)):
            panel.refresh()
        self.assertEqual([row[-1].text() for row in panel.angle_cells], ["PASS", "보류", "FAIL"])
        self.assertEqual(panel.angle_cells[1][2].text(), "4.00°")
        self.assertIn("해상도", panel.angle_cells[1][-1].toolTip())
        self.assertEqual(panel.position_cells[2][1].text(), "-166.00")
        panel.canvas.grab()
        node = panel.node
        panel.hide()
        poses = [call.args[1] for call in node.request.call_args_list if call.args[0] == SET_POSES]
        self.assertIsNotNone(confirmed_angles(poses[-1], DEFAULT_CENTERS, (0, 0, 0)))
        self.assertFalse(panel.needs_restore)
        self.assertFalse(panel.canvas.results)

    def test_timeout_and_request_failure(self):
        """시간 초과와 서비스 거절 모두 이전 결과를 지우고 재시도를 허용한다."""
        panel = self.panel
        panel.apply.click()
        panel.deadline = 0
        panel.refresh()
        self.assertIsNone(panel.capture)
        self.assertIn("보류", panel.status.text())
        panel.node.request.side_effect = [(True, Scene()), (False, None),
                                          (True, Boolean(data=True)), (True, Scene())]
        panel.apply.click()
        self.assertIn("요청 실패", panel.canvas.message)
        self.assertTrue(panel.apply.isEnabled())
        self.assertEqual(panel.angle_cells[0][-1].text(), "—")

    def test_reject_then_reset(self):
        """폭이 길이보다 커지면 장면 변경을 막고 복원 버튼으로 모든 크기 입력을 되돌린다."""
        panel = self.panel
        panel.size_inputs[1][1].setValue(70)
        panel.apply.click()
        self.assertIn("부품 B", panel.canvas.message)
        panel.node.request.assert_not_called()
        panel.restore.click()
        self.assertEqual([tuple(field.value() for field in row) for row in panel.size_inputs],
                         list(DEFAULT_SIZES))
