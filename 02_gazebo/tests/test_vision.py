"""비전 기반 파지. 합성 카메라와 Gazebo 기준 자세를 분리해 각 오류가 드러나는지 확인한다."""
import math
import time
import unittest
from dataclasses import replace
from unittest.mock import Mock, patch

import numpy as np
from gz.msgs10.pointcloud_packed_pb2 import PointCloudPacked

from automation.assessment import Frame, ObservationError
from automation.conveyor import track
from automation.cycle import run_cycle
from automation.plan import GraspTarget, Settings, sequence, vertical_pose
from automation.vision import assess_camera, assess_gripper, camera_target, estimate_surface
from automation.workcell import Workcell
from services.joints import HOME
from services.point_cloud import POINT_TOPIC


def camera_image(angle=30, center=(492, 133), blocked=False, support_height=0):
    """작업대 카메라의 각 픽셀 중심에서 광선을 쏴 직육면체 윗면과 만나는 점만 만든다."""
    rows, columns = np.indices((240, 320))
    focal = 320 / (2 * math.tan(0.84 / 2))
    upward = (120 - rows - 0.5) / focal
    leftward = (160 - columns - 0.5) / focal
    distance = 840 - support_height
    x = 640 + distance * upward - center[0]
    y = -60 + distance * leftward - center[1]
    cosine, sine = math.cos(math.radians(angle)), math.sin(math.radians(angle))
    inside = (np.abs(x * cosine + y * sine) <= 30) & (np.abs(y * cosine - x * sine) <= 20)
    depth = np.where(inside, distance / 1000, 0.90)
    if blocked:
        depth[181:184, 75:78] = 0.70
    points = np.stack((depth, depth * leftward, depth * upward), axis=-1).astype("<f4")
    message = PointCloudPacked(width=320, height=240, row_step=320*12, point_step=12)
    message.header.stamp.sec = 1
    for index, name in enumerate("xyz"):
        field = message.field.add(name=name, offset=index*4, count=1)
        field.datatype = field.FLOAT32
    message.data = points.tobytes()
    return message


def observation(angle=30, seconds=1, center=(492, 133, 795)):
    """손가락 중점과 실제 회전각으로 두 손가락 위치를 만든다. 부품의 기준 자세는 30°다."""
    x, y, z = center
    horizontal = 40 * math.sin(math.radians(angle))
    lateral = 40 * math.cos(math.radians(angle))
    return Frame(seconds, (492, 133, 780), (x+horizontal, y-lateral, z),
                 (x-horizontal, y+lateral, z), 30)


class VisionTest(unittest.TestCase):
    def test_conveyor_tracking_preserves_approach_time(self):
        """최대 보상에서 마지막 한 장을 더 기다리다 파지 요청 시점을 놓치는 조건을 재현한다."""
        cell = Mock()
        # 19mm/s로 움직이는 부품을 첫 435ms부터 250ms 간격으로 촬영한다.
        # 픽셀 단위로 바뀌는 윗면 중심에서 속력을 추정하므로 실제 속력과 약간 다르다.
        timestamps = iter(range(435, 6000, 250))

        def capture(previous, minimum_age):
            milliseconds = next(timestamps)
            seconds = milliseconds / 1000
            x = 680 - 19 * seconds
            image = camera_image(0, (x, 150), support_height=20)
            image.header.stamp.sec = milliseconds // 1000
            image.header.stamp.nsec = milliseconds % 1000 * 1_000_000
            cell.latest_frame.return_value.seconds = seconds
            return image, replace(observation(0, seconds), part=(x, 150, 800), part_yaw=0)

        cell.capture.side_effect = capture
        settings = Settings(conveyor_speed=19, pick_x=518, pick_y=150, grip_delay_ms=500,
                            grip_compensation_ms=500)
        details = {}
        target = track(cell, settings, observation(0, 0), details, Mock())
        self.assertEqual(target.x, 518)
        self.assertGreaterEqual(details["planned_request_seconds"] - details["last_seconds"], 4.2)

    def test_conveyor_height(self):
        """20mm 벨트 위의 윗면은 베이스 기준 80mm다. 기존 작업대용 높이 필터와 구분한다."""
        image = camera_image(0, (680, 150), support_height=20)
        with self.assertRaisesRegex(ValueError, "부품"):
            estimate_surface(image)
        surface = estimate_surface(image, support_height=20)
        self.assertLess(math.dist(surface.center, (680, 150, 80)), 2)

    def test_real_pixel_grid(self):
        """출발 구역의 경계, 대각선과 직각에서 3차원 중심과 180° 대칭 방향을 검증한다."""
        for angle, center in ((0, (490, 100)), (30, (492, 133)), (90, (500, 180)), (135, (520, 220))):
            with self.subTest(angle=angle):
                message = camera_image(angle, center)
                surface = estimate_surface(message)
                target = camera_target(surface)
                reference = replace(observation(), part=(*center, 780), part_yaw=angle)
                metrics, reason = assess_camera(message, surface, reference, target)
                self.assertIsNone(reason)
                self.assertAlmostEqual(target.height, 795, places=2)
                self.assertLessEqual(abs(target.yaw), 90)
                self.assertLessEqual(metrics["position_error_mm"], 2)
                if angle == 135:
                    self.assertAlmostEqual(target.yaw, -45, delta=1)

    def test_target_follows_camera_only(self):
        """같은 점군에 다른 시험 배치값을 넣어도 접근·하강 관절은 실측 목표만 따른다."""
        target = camera_target(estimate_surface(camera_image(27, (508, 160))))
        first = Settings(vision_guided=True, part_angle=30)
        second = replace(first, pick_x=520, pick_y=220, part_angle=80)
        steps = sequence(first, target)
        self.assertEqual(steps, sequence(second, target))
        self.assertAlmostEqual(target.x, 508, delta=1)
        self.assertAlmostEqual(target.y, 160, delta=1)
        self.assertAlmostEqual(target.yaw, 27, delta=1)
        for _, joints, _ in steps[:-1]:
            self.assertAlmostEqual(joints[0] - joints[5], target.yaw)
        self.assertEqual(steps[1][1], vertical_pose(target.x, target.y, target.height, 68, target.yaw))
        self.assertEqual(steps[-1][1], HOME)
        with self.assertRaises(ValueError):
            sequence(first)

    def test_target_mismatch(self):
        """인식 오차 1°는 통과해도 29°를 15° 목표로 바꿔 전달한 결함은 검출해야 한다."""
        message = camera_image()
        surface = replace(estimate_surface(message), yaw=29)
        target = replace(camera_target(surface), yaw=15)
        metrics, reason = assess_camera(message, surface, observation(), target)
        self.assertEqual(metrics["angle_error_deg"], 1)
        self.assertEqual(metrics["target_angle_error_deg"], 14)
        self.assertIn("목표 불일치", reason)

    def test_finger_feedback(self):
        """하강 후 실제 손가락 위치로 방향과 중심을 측정한다. 관절 목표값을 정답으로 복사하지 않는다."""
        target = GraspTarget(492, 133, 795, 30)
        metrics = {}
        self.assertIsNone(assess_gripper(observation(), target, metrics))
        self.assertAlmostEqual(metrics["actual_angle_deg"], 30)
        self.assertTrue(assess_gripper(observation(24), target, metrics))
        self.assertAlmostEqual(metrics["control_angle_error_deg"], 6)
        self.assertTrue(assess_gripper(observation(center=(492, 133, 796.1)), target, metrics))

    def test_no_motion_on_invalid_observation(self):
        """가림과 범위 밖은 미완료, 측정에 성공했지만 기준을 초과하면 실패다. 모두 접근 전에 멈춘다."""
        for message, expected in ((camera_image(blocked=True), "INCOMPLETE"),
                                  (camera_image(center=(520, -170)), "INCOMPLETE"),
                                  (camera_image(angle=15), "FAIL"),
                                  (camera_image(center=(510, 133)), "FAIL")):
            with self.subTest(expected=expected):
                cell = Mock(joints=HOME)
                cell.prepare.return_value = observation()
                cell.capture.return_value = message, observation()
                settings = Settings(vision_guided=True, part_angle=30)
                outcome = run_cycle(cell, settings, Mock())
                self.assertEqual(outcome["result"], expected)
                cell.move.assert_not_called()

    def test_no_gripping_on_wrong_direction(self):
        """명령한 관절값에 도달해도 관측한 손가락이 6° 틀어졌다면 닫기 전에 복귀한다."""
        cell = Mock(joints=HOME)
        cell.prepare.return_value = observation()
        cell.capture.return_value = camera_image(), observation()
        cell.latest_frame.return_value = observation(seconds=4)

        def move(target, duration, holding=False):
            cell.joints = target
            return [observation(24), observation(24, 1.1)]
        cell.move.side_effect = move
        settings = Settings(vision_guided=True, part_angle=30)
        outcome = run_cycle(cell, settings, Mock())
        self.assertEqual(outcome["result"], "FAIL")
        self.assertIn("하강 후", outcome["reason"])
        self.assertTrue(all(call.args[0][-1] >= 68 for call in cell.move.call_args_list))
        self.assertEqual(cell.joints, HOME)

    def test_invalid_options(self):
        """지정 좌표 모드의 회전 요청과 범위 밖 각도, 문자열로 보낸 모드 값을 거부한다."""
        for options in (dict(part_angle=30), dict(vision_guided="false"),
                        dict(vision_guided=True, part_angle=-1), dict(vision_guided=True, part_angle=361)):
            with self.assertRaises(ValueError):
                Settings(**options)


class CaptureTest(unittest.TestCase):
    def test_latest_frame_from_this_round(self):
        """이전 회차의 정지 화면을 무시하고 부품 배치 후 새 촬영과 같은 시각의 기준을 사용한다."""
        with patch("automation.workcell.GazeboNode"):
            cell = Workcell(Mock())
        cell.ready = Mock(return_value=True)
        start = observation(seconds=0.6)
        cell.frames.extend((start, observation(seconds=1.008), observation(seconds=1.15)))
        stale = PointCloudPacked()
        stale.header.stamp.nsec = 700_000_000
        fresh = camera_image()
        messages = iter([stale, fresh])

        def deliver(*args, **kwargs):
            cell.gazebo.subscribe.call_args.args[2](next(messages))
        with patch("automation.workcell.rclpy.spin_once", side_effect=deliver):
            image, reference = cell.capture(start)
        self.assertIs(image, fresh)
        self.assertEqual(reference.seconds, 1.008)
        cell.gazebo.unsubscribe.assert_called_once_with(POINT_TOPIC)

    def test_missing_camera(self):
        """카메라가 응답하지 않아도 구독을 정리하고 후속 명령을 실행하지 않는다."""
        with patch("automation.workcell.GazeboNode"):
            cell = Workcell(Mock())
        now = time.monotonic()
        with patch("automation.workcell.time.monotonic", side_effect=[now, now+5]), \
                self.assertRaisesRegex(ObservationError, "시간 초과"):
            cell.capture(observation())
        cell.gazebo.unsubscribe.assert_called_once_with(POINT_TOPIC)
