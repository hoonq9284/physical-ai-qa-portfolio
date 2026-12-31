"""가상 센서의 점 형식, 영역 분리, 화면 투영과 이전 프레임 제거를 검증한다."""
import os
import unittest
from unittest.mock import patch

import numpy as np
from gz.msgs10.pointcloud_packed_pb2 import PointCloudPacked
from PyQt5.QtWidgets import QApplication

from services.cloud_view import CloudPanel, rasterize, view_axes
from services.point_cloud import ARM, OTHER, SIDE, TABLE, TOP, PointCloud, classify, read_positions

INTRINSICS = (358.28445, 0, 160, 0, 358.28445, 120, 0, 0, 1)


def sample(big_endian=False):
    """필드 순서를 섞고 행마다 8바이트를 비워 고정 간격을 가정한 파서를 걸러낸다."""
    message = PointCloudPacked(width=320, height=240, is_bigendian=big_endian,
                               row_step=320*24+8, point_step=24)
    for name, offset in (("z", 8), ("x", 0), ("y", 4)):
        field = message.field.add(name=name, offset=offset, count=1)
        field.datatype = field.FLOAT32
    data = bytearray(message.row_step*message.height)
    points = np.ndarray((240, 320, 3), dtype=">f4" if big_endian else "<f4",
                        buffer=data, strides=(message.row_step, message.point_step, 4))
    points[:, :, 0] = 0.9
    points[170:196, 69:86] = (0.84, 0.193, -0.148)
    points[173, 86] = (0.87, 0.174, -0.148)
    points[20, 30] = (0.87, -0.1, -0.148)
    points[10, 10] = (0.45, 0.02, 0.04)
    points[0, 0, 0] = np.inf
    points[0, 1, 1] = np.nan
    points[0, 2, 0] = 0
    message.data = bytes(data)
    return message


class PointCloudTest(unittest.TestCase):
    def test_sensor_format_and_axes(self):
        """두 바이트 순서에서 m → mm 및 카메라 축 → 베이스 축이 동일해야 한다."""
        for big_endian in (True, False):
            message = sample(big_endian)
            np.testing.assert_allclose(read_positions(message)[182, 77], (840, 193, -148))
            result = classify(message, INTRINSICS)
            self.assertEqual(result.total, 76800)
            self.assertEqual(len(result.positions), 76797)
            np.testing.assert_allclose(result.positions[result.regions == TOP][0], (492, 133, 60), atol=.001)

    def test_segmentation(self):
        """부품 근처의 옆면만 포함하고 같은 높이의 먼 점은 기타로 둔다."""
        frame = classify(sample(), INTRINSICS)
        self.assertEqual(np.count_nonzero(frame.selection("윗면만")), 17 * 26)
        self.assertEqual(np.count_nonzero(frame.selection("부품만")), 17 * 26 + 1)
        counts = np.bincount(frame.regions)
        self.assertEqual([counts[i] for i in (ARM, SIDE, OTHER)], [1, 1, 1])
        self.assertEqual(counts[TABLE], 76797 - 445)

    def test_no_calibration(self):
        """내부 파라미터 수신 전에는 추정 부품을 표시하지 않는다."""
        frame = classify(sample(), ())
        self.assertTrue(frame.part_status)
        self.assertFalse(frame.selection("부품만").any())

    def test_bad_packet(self):
        """잘린 데이터 및 필드가 없는 메시지를 거부한다."""
        short, missing = sample(), sample()
        short.data = short.data[:-1]
        del missing.field[0]
        for message in (short, missing):
            with self.assertRaises(ValueError):
                read_positions(message)

    def test_rotation(self):
        """시점 회전은 점 사이 거리를 보존하며 한 바퀴 돌면 같은 화면으로 돌아온다."""
        axes = view_axes(32, 25)
        np.testing.assert_allclose(axes @ axes.T, np.eye(3), atol=1e-6)
        np.testing.assert_allclose(axes, view_axes(392, 25), atol=1e-6)

    def test_nearest_visible(self):
        """같은 픽셀에 두 점이 겹치면 입력 순서와 관계없이 가까운 점을 보여 준다."""
        pixels = np.array([[5, 5, 12], [5, 5, 8], [-10, -10, 15]], dtype=float)
        colors = np.array([0xff123456, 0xff654321, 0xff999999], dtype=np.uint32)
        for step in (1, -1):
            image = rasterize(pixels[::step], colors[::step], 10, 10, 3)
            self.assertEqual(image.pixel(5, 5), 0xff123456)

    def test_late_frame_after_reopen(self):
        """탭을 닫고 다시 연 뒤 이전 구독에서 도착한 메시지는 표시하지 않는다."""
        os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
        application = QApplication.instance() or QApplication([])
        panel = CloudPanel()
        self.addCleanup(panel.close)
        self.addCleanup(panel.canvas.close)
        with patch("services.cloud_view.GazeboNode") as stream:
            panel.show()
            old_callback = stream.return_value.subscribe.call_args.args[2]
            panel.hide()
            panel.show()
            old_callback(sample())
            panel.refresh()
            self.assertIsNone(panel.canvas.frame)
            stream.return_value.subscribe.call_args.args[2](sample())
            panel.refresh()
            self.assertIsNotNone(panel.canvas.frame)

    def test_fixed_table_while_arm_moves(self):
        """팔 높이만 바뀐 두 영상에서 작업대의 점은 같은 화면 좌표에 있어야 한다."""
        os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
        application = QApplication.instance() or QApplication([])
        panel = CloudPanel()
        self.addCleanup(panel.close)
        self.addCleanup(panel.canvas.close)
        positions = []
        with patch("services.cloud_view.rasterize", wraps=rasterize) as draw:
            for height in (450, 650):
                points = np.array([[640, 0, 0], [420, 100, height]], dtype=np.float32)
                panel.canvas.set_frame(PointCloud(2, points, np.array([TABLE, ARM]), ""))
                panel.canvas.grab()
                positions.append(draw.call_args.args[0][0, :2].copy())
        np.testing.assert_allclose(positions[0], positions[1], atol=1e-4)

    def test_switch_filter_and_clear(self):
        """필터와 시점 전환, 수신 중단 시 잔상 제거, 탭 종료 시 구독 해제를 확인한다."""
        os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
        application = QApplication.instance() or QApplication([])
        panel = CloudPanel()
        self.addCleanup(panel.close)
        self.addCleanup(panel.canvas.close)
        with patch("services.cloud_view.GazeboNode") as stream:
            panel.show()
            panel.intrinsics = INTRINSICS
            stream.return_value.subscribe.call_args.args[2](sample())
            panel.refresh()
            panel.buttons.buttons()[1].click()
            self.assertEqual(panel.numbers[3].text(), "443")
            panel.buttons.buttons()[2].click()
            self.assertEqual(panel.numbers[3].text(), "442")
            panel.overhead.click()
            self.assertEqual(panel.canvas.elevation, 90)
            panel.reset.click()
            self.assertEqual(panel.canvas.zoom, 1)
            panel.last_received -= 3
            panel.refresh()
            self.assertIsNone(panel.canvas.frame)
            self.assertEqual(panel.numbers[1].text(), "—")
            panel.hide()
            self.assertEqual(stream.return_value.unsubscribe.call_count, 2)
