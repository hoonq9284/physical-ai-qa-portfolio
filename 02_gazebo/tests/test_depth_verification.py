"""부품 중심 추정과 Gazebo 기준값을 별도로 구성해 두 경로의 오류를 분리한다."""
import unittest
from math import nan

import numpy as np
from gz.msgs10.pose_v_pb2 import Pose_V

from automation.depth_verification import MeasurementUnavailable, assess_position, measure_surface
from services.depth_reference import reference_at, surface_center

# 현재 Gazebo의 /workcell/camera_info와 같은 픽셀 단위의 카메라 행렬.
INTRINSICS = (358.2844519466586, 0, 160, 0, 358.2844519466586, 120, 0, 0, 1)


def tabletop():
    """실제 시작 위치에서 관측한 17 × 26픽셀의 윗면을 합성한다."""
    depths = np.full((240, 320), 900.)
    depths[170:196, 69:86] = 840
    return depths


class SurfaceTest(unittest.TestCase):
    def test_depth_to_robot(self):
        """짝수 높이의 중심을 정수로 잘라내지 않고 카메라와 베이스 축을 검증한다."""
        result = measure_surface(tabletop(), INTRINSICS)
        self.assertEqual(result.bounds, (69, 170, 85, 195))
        self.assertEqual(result.center, (77, 182.5))
        np.testing.assert_allclose(result.camera, (-193.422, 147.704, 840), atol=.001)
        np.testing.assert_allclose(result.base, (492.296, 133.422, 60), atol=.001)
        self.assertEqual(assess_position(result.base, (492, 133, 60))[1], "PASS")

    def test_new_location_and_noise(self):
        """부품을 화면 오른쪽으로 옮기면 로봇 Y만 감소한다. 고립된 잡음은 포함하지 않는다."""
        shifted = np.roll(tabletop(), 100, axis=1)
        shifted[110, 100] = 840
        result = measure_surface(shifted, INTRINSICS)
        self.assertEqual(result.center, (177, 182.5))
        np.testing.assert_allclose(result.base, (492.296, -101.029, 60), atol=.001)

    def test_depth_is_measured(self):
        """설계 높이를 정답으로 복사하지 않고 입력 깊이에서 높이를 계산한다."""
        depths = tabletop()
        depths[depths == 840] = 841.5
        self.assertAlmostEqual(measure_surface(depths, INTRINSICS).base[2], 58.5)

    def test_unreliable_image(self):
        """누락, 화면 잘림, 중복, 손가락 가림, 무효 깊이가 발생하면 위치 판정을 보류한다."""
        duplicate = tabletop()
        duplicate[50:76, 120:137] = 840
        hidden = tabletop()
        hidden[170:175, 69:86] = 750
        missing = tabletop()
        missing[183, 73] = nan
        for name, image in (("empty", np.full((240, 320), 900.)),
                            ("border", np.roll(tabletop(), -69, axis=1)),
                            ("two parts", duplicate), ("blocked", hidden), ("missing", missing)):
            with self.subTest(name=name), self.assertRaises(MeasurementUnavailable):
                measure_surface(image, INTRINSICS)

    def test_position_threshold(self):
        """허용 경계 2mm는 통과, 반올림하면 경계처럼 보이는 초과값도 실패다."""
        for point, verdict in (((2, 0, 0), "PASS"), ((2.0001, 0, 0), "FAIL"),
                               ((1.5, 1.5, 0), "FAIL"), ((0, 0, -2.1), "FAIL")):
            self.assertEqual(assess_position(point, (0, 0, 0))[1], verdict)
        with self.assertRaises(MeasurementUnavailable):
            assess_position((nan, 0, 0), (0, 0, 0))


class ReferenceTest(unittest.TestCase):
    def test_model_to_top_surface(self):
        """질량 변경으로 교체한 부품도 월드 중심에서 베이스 기준 윗면으로 변환한다."""
        message = Pose_V()
        part = message.pose.add(name="orange_part_alt", id=12)
        part.position.x, part.position.y, part.position.z = .52, -.17, .78
        part.orientation.w = 1
        self.assertEqual(surface_center(message), (12, (520, -170, 60)))
        part.position.z = .85
        self.assertIsNone(surface_center(message))
        part.position.z = .78
        part.orientation.x, part.orientation.w = 1, 0
        self.assertIsNone(surface_center(message))
        part.orientation.x, part.orientation.w = 0, 1
        message.pose.add(name="orange_part", id=13)
        self.assertIsNone(surface_center(message))

    def test_bracketing(self):
        """영상 시각의 앞뒤 두 표본을 보간한다. 도착 순서상 최신 위치를 쓰지 않는다."""
        before = (1, (490, 100, 60))
        after = (1, (490.08, 100, 60))
        result = reference_at([(1, before), (1.016, after), (1.03, None)], 1.004)
        self.assertAlmostEqual(result[0], 490.02)

    def test_missing_or_unstable_reference(self):
        """시각 불일치, 이동, 교체 도중에는 PASS와 FAIL 어느 쪽도 확정하지 않는다."""
        part = (1, (490, 100, 60))
        for samples in ([], [(1, part)], [(1, part), (1.1, part)], [(1, part), (1.016, None)],
                        [(1, part), (1.016, (2, part[1]))],
                        [(1, part), (1.016, (1, (492, 100, 60)))]):
            with self.subTest(samples=samples), self.assertRaises(MeasurementUnavailable):
                reference_at(samples, 1.008)
