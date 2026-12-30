"""카메라 원본의 단위와 화면에서 클릭한 두 지점의 대응 관계를 확인한다."""
import os
import struct
import unittest
from unittest.mock import Mock

from PyQt5.QtCore import QPoint, Qt
from PyQt5.QtTest import QTest
from PyQt5.QtWidgets import QApplication
from sensor_msgs.msg import Image

from services.depth import DepthPanel, read_depth


def message(first=0.90, second=0.84, big_endian=False):
    # 각 행의 마지막 4바이트는 여백이다. 깊이값에 포함해서는 안 된다.
    data = struct.pack((">" if big_endian else "<") + "ff4xff4x",
                       first, second, 0, float("inf"))
    return Image(width=2, height=2, encoding="32FC1", is_bigendian=int(big_endian),
                 step=12, data=data)


class DepthTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
        cls.application = QApplication.instance() or QApplication([])

    def test_units_and_padding(self):
        """바이트 순서와 행 여백에 상관없이 미터 입력을 밀리미터로 변환한다."""
        for big_endian in (False, True):
            depths = read_depth(message(big_endian=big_endian))
            self.assertAlmostEqual(depths[0, 0], 900, places=3)
            self.assertAlmostEqual(depths[0, 1], 840, places=3)

    def test_missing_bytes(self):
        """한 행이라도 잘린 영상은 이전 값과 섞지 않고 거부한다."""
        image = message()
        image.data.pop()
        with self.assertRaises(ValueError):
            read_depth(image)

    def test_select_same_frame(self):
        """무효 픽셀을 무시하고 첫 지점 선택 시점의 프레임에서 두 깊이를 모두 읽는다."""
        panel = DepthPanel(Mock())
        self.addCleanup(panel.close)
        panel.manual.click()
        panel.show()
        panel.receive(message())
        for x in (100, 300):
            QTest.mouseClick(panel.map_view, Qt.LeftButton, pos=QPoint(x, 225))
        self.assertFalse(panel.points)
        QTest.mouseClick(panel.map_view, Qt.LeftButton, pos=QPoint(100, 75))
        panel.receive(message(second=0.6))
        QTest.mouseClick(panel.map_view, Qt.LeftButton, pos=QPoint(300, 75))
        self.assertIn("60.0 mm", panel.difference.text())
        panel.reset.click()
        self.assertFalse(panel.points)
        self.assertIsNone(panel.depths)
        panel.hide()
        panel.node.destroy_subscription.assert_called_once()

    def test_auto_panel_never_reuses_previous_result(self):
        """같은 화면에서 PASS 이후 오차 초과, 기준 누락, 미검출 순으로 바꾸며 잔상 여부를 본다."""
        import numpy as np
        from services.depth_reference import MeasurementUnavailable

        panel = DepthPanel(Mock())
        self.addCleanup(panel.close)
        panel.reference = Mock(intrinsics=(358.28445, 0, 160, 0, 358.28445, 120, 0, 0, 1))
        panel.reference.at.side_effect = [(492, 133, 60), (492, 138, 60),
                                          MeasurementUnavailable("기준 누락")]
        depths = np.full((240, 320), 900.)
        depths[170:196, 69:86] = 840
        for text in ("PASS", "FAIL", "판정 보류"):
            panel.pending = depths, 1.25
            panel.verify()
            self.assertIn(text, panel.status.text())
        self.assertEqual(panel.values[-1].text(), "—")
        panel.pending = np.full_like(depths, 900), 1.5
        panel.verify()
        self.assertIsNone(panel.measurement)
        self.assertTrue(all(value.text() == "—" for value in panel.values))
        panel.manual.click()
        self.assertIsNone(panel.reference)
        self.assertIsNone(panel.depths)
