"""컨베이어 실습의 카메라 시간, 조기 닫힘 명령, 실제 파지 오차와 시험 중단을 검증한다."""
import unittest
from types import SimpleNamespace
from unittest.mock import Mock, patch

from automation.assessment import Frame, ObservationError
from automation.conveyor import ConveyorFailure, assess_contact, predict_arrival, track, wait_for_grip
from automation.cycle import run_cycle
from automation.plan import Settings, sequence
from services.joints import HOME


def finger_sample(seconds, part_x, gap, part_y=150):
    # 양손의 중심을 파지선에 고정한다. 손가락 중심에서 안쪽 면까지의 거리는 각각 6mm다.
    half_distance = gap / 2 + 6
    return Frame(seconds, (part_x, part_y, 800), (515, 150-half_distance, 815),
                 (515, 150+half_distance, 815), 0)


class ConveyorTest(unittest.TestCase):
    def test_settings(self):
        """최솟값과 최댓값은 허용한다. 지연 단독 사용, 비전 고정 파지나 펜스와 혼용은 거절한다."""
        for speed, delay in ((10, 0), (20, 500)):
            settings = Settings(conveyor_speed=speed, grip_delay_ms=delay)
            with self.assertRaisesRegex(ValueError, "카메라"):
                sequence(settings)
        for speed in (True, 9, 21, 15.5):
            with self.subTest(speed=speed), self.assertRaises(ValueError):
                Settings(conveyor_speed=speed)
        for options in (dict(grip_delay_ms=1), dict(conveyor_speed=15, grip_delay_ms=501),
                        dict(conveyor_speed=15, grip_delay_ms=-1), dict(conveyor_speed=15, grip_width=40),
                        dict(conveyor_speed=15, vision_guided=True, fence_height=190)):
            with self.subTest(options=options), self.assertRaises(ValueError):
                Settings(**options)

    def test_arrival_from_camera_time(self):
        """프레임 간격이 달라도 촬영 시각과 X좌표로 속력과 절대 도착 시각을 복원한다."""
        for speed in (10, 15, 20):
            samples = [(200 + t, 665 - t*speed) for t in (0, 0.25, 0.75, 1, 1.5, 2)]
            measured, arrival = predict_arrival(samples, 515)
            self.assertAlmostEqual(measured, speed)
            self.assertAlmostEqual(arrival, 200 + 150/speed)

    def test_compensation_range(self):
        """컨베이어에서만 정수 0~500ms를 허용한다. 지연보다 큰 보상도 유효한 시험 조건이다."""
        with self.assertRaisesRegex(ValueError, "컨베이어"):
            Settings(grip_compensation_ms=100)
        for invalid in (-1, 501, 0.5, True, "300", None):
            with self.subTest(invalid=invalid), self.assertRaisesRegex(ValueError, "지연 보상"):
                Settings(conveyor_speed=15, grip_compensation_ms=invalid)
        for valid in (0, 1, 499, 500):
            self.assertEqual(Settings(conveyor_speed=15, grip_compensation_ms=valid).grip_compensation_ms, valid)

    def test_unusable_observations(self):
        """표본 부족, 중복, 공백, 유효하지 않은 값과 이미 파지선을 지난 경우에는 외삽하지 않는다."""
        samples = [(i/2, 640-i*5) for i in range(6)]
        for values in (samples[:4], samples[:2]+samples[1:], samples[:2]+samples[3:],
                       samples + [(3, float("nan"))], [(i/4, 640-i) for i in range(5)]):
            with self.subTest(values=values), self.assertRaises(ObservationError):
                predict_arrival(values, 515)
        with self.assertRaisesRegex(ObservationError, "파지선"):
            predict_arrival(samples, 620)
        for direction in (0, 1):
            with self.assertRaises(ConveyorFailure):
                predict_arrival([(i/2, 630+i*direction) for i in range(6)], 515)

    def track_samples(self, delay, compensation, now=5):
        """카메라 속력은 15mm/s, Gazebo 기준점은 1mm 앞에 둔다. 파지선 도착 예측값은 11초다."""
        cell = Mock()
        cell.latest_frame.return_value.seconds = now
        captures, surfaces = [], []
        for index in range(21):
            seconds = index / 4
            x = 680 - seconds*15
            message = Mock()
            message.header.stamp.sec = int(seconds)
            message.header.stamp.nsec = int((seconds % 1)*1e9)
            captures.append((message, finger_sample(seconds, x-1, 68)))
            surfaces.append(SimpleNamespace(center=(x, 150, 80), yaw=0))
        cell.capture.side_effect = captures
        details = {"delay_ms": delay}
        settings = Settings(pick_x=515, pick_y=150, conveyor_speed=15,
                            grip_delay_ms=delay, grip_compensation_ms=compensation)
        with patch("automation.conveyor.estimate_surface", side_effect=surfaces):
            grasp = track(cell, settings, Mock(), details, Mock())
        self.assertEqual((grasp.x, grasp.y, grasp.height), (515, 150, 815))
        self.assertEqual(details["peak_camera_error_mm"], 1)
        self.assertAlmostEqual(details["arrival_seconds"], 11)
        return details

    def test_tracking(self):
        """TC-005~008과 지연 없는 기준 조건에서 파지 요청 및 닫힘 명령 시각을 각각 검증한다."""
        for delay, compensation, request, close in (
                (0, 0, 10.2, 10.2), (500, 0, 10.2, 10.7), (500, 500, 9.7, 10.2),
                (500, 200, 10.0, 10.5), (200, 500, 9.7, 9.9), (0, 500, 9.7, 9.7)):
            with self.subTest(delay=delay, compensation=compensation):
                details = self.track_samples(delay, compensation)
                self.assertAlmostEqual(details["planned_request_seconds"], request)
                self.assertAlmostEqual(details["close_seconds"], close)
                # 물리 시계가 대기한 시간만큼 흘러가는 가상 작업대에서 두 대기 구간을 구분한다.
                cell = Mock()
                frame = cell.latest_frame.return_value
                frame.seconds = 9.0

                def advance(seconds):
                    frame.seconds += seconds

                cell.observe_for.side_effect = advance
                wait_for_grip(cell, details, Mock())
                self.assertAlmostEqual(details["request_seconds"], request)
                self.assertAlmostEqual(frame.seconds, close)
                self.assertEqual(cell.observe_for.call_count, 2 if delay else 1)

    def test_first_frame_timing_with_maximum_compensation(self):
        """촬영 시작 시점을 1ms씩 옮겨도 속력 과대 추정 때문에 접근 시간이 부족해지지 않아야 한다."""
        # 4Hz 카메라의 한 주기(250ms)를 모두 검사한다. 마지막 촬영 후 판단까지 30ms를 가정한다.
        # 영상 투영은 별도 테스트에서 검증하고 여기서는 인식 결과와 Gazebo 기준 위치만 만든다.
        cell = SimpleNamespace()
        cell.latest_frame = lambda: cell.current

        def capture(previous, minimum_age):
            milliseconds = next(timestamps)
            seconds = milliseconds / 1000
            stamp = SimpleNamespace(sec=milliseconds // 1000, nsec=milliseconds % 1000 * 1_000_000)
            message = SimpleNamespace(header=SimpleNamespace(stamp=stamp))
            message.surface = SimpleNamespace(center=(680 - measured * seconds, 150, 80), yaw=0)
            cell.current = SimpleNamespace(seconds=seconds + 0.030)
            return message, finger_sample(seconds, 680 - speed * seconds, 68)

        cell.capture = capture
        with patch("automation.conveyor.estimate_surface", new=lambda message, support_height: message.surface):
            for speed, measured in ((15, 15.05), (15, 15.15), (20, 20.37)):
                settings = Settings(conveyor_speed=speed, pick_x=515, pick_y=150,
                                    grip_delay_ms=500, grip_compensation_ms=500)
                for first in range(250, 500):
                    with self.subTest(speed=speed, measured=measured, first_ms=first):
                        timestamps = iter(range(first, 6000, 250))
                        details = {}
                        track(cell, settings, None, details, lambda *args, **kwargs: None)
                        self.assertGreaterEqual(details["planned_request_seconds"], cell.current.seconds + 4.2)

    def test_compensated_deadlines(self):
        """지연이 길어도 보상으로 앞당긴 요청 시점까지 접근할 수 있어야 한다."""
        self.track_samples(500, 0, now=5.8)
        # 도착 11초, 500ms 보상 시 9.7초에 파지 요청. 정확히 4.2초 남은 경계는 허용한다.
        self.track_samples(500, 500, now=5.5)
        with self.assertRaisesRegex(ObservationError, "접근·하강"):
            self.track_samples(500, 500, now=5.501)
        # 닫힘 예정 시점(10.2초)이 남아 있어도 파지 요청 시점(9.7초)을 놓치면 중단한다.
        cell = Mock()
        cell.latest_frame.return_value.seconds = 9.8
        with self.assertRaisesRegex(ObservationError, "요청 시점 경과"):
            wait_for_grip(cell, self.track_samples(500, 500), Mock())
        cell.observe_for.assert_not_called()

    def test_first_contact(self):
        """비교 기준은 최초 접촉 추정 시점이다. 닫힌 뒤 부품이 가운데로 밀려도 첫 오차를 유지한다."""
        for offset in (3, 3.01, 7.5):
            details = {"arrival_seconds": 1}
            samples = [finger_sample(0.2, 527, 68), finger_sample(1, 515-offset, 40.1),
                       finger_sample(1.1, 515, 40)]
            reason = assess_contact(samples, details)
            self.assertEqual(reason is None, offset <= 3)
            self.assertAlmostEqual(details["contact_error_mm"], offset)
            self.assertAlmostEqual(details["movement_during_close_mm"], 12+offset)
            self.assertEqual(details["contact_seconds"], 1)

    def test_movement_and_both_axes(self):
        """정지 부품, 미닫힘, X와 Y를 합성한 오차 초과를 각각 재현한다."""
        for start, end, keyword in ((515, finger_sample(1, 515, 40), "이동"),
                                    (527, finger_sample(1, 515, 42), "닫히지"),
                                    (527, finger_sample(1, 512, 40, 152), "중심")):
            reason = assess_contact([finger_sample(0, start, 68), end], {"arrival_seconds": 1})
            self.assertIn(keyword, reason)

    def test_abort_before_approach(self):
        """관측 불가와 허용 오차 초과를 구분한다. 두 경우 모두 관절은 멈추고 벨트를 정리한다."""
        for exception, expected in ((ObservationError("촬영 누락"), "INCOMPLETE"),
                                    (ConveyorFailure("속력 오차"), "FAIL")):
            cell = Mock(joints=HOME, command_count=0, conveyor_pending=True)
            with patch("automation.conveyor.install_belt") as install, \
                    patch("automation.conveyor.track", side_effect=exception):
                outcome = run_cycle(cell, Settings(conveyor_speed=15), Mock())
            self.assertEqual(outcome["result"], expected)
            self.assertTrue(outcome["stop"])
            cell.move.assert_not_called()
            speeds = [call.args[0].data for call in install.return_value.publish.call_args_list]
            self.assertEqual(speeds, [-0.015, 0])
            cell.remove_part.assert_called_once_with("conveyor")
            self.assertFalse(cell.conveyor_pending)

    def test_cleanup_failure(self):
        """제거 응답이 불확실하면 재사용을 막고 초기 오류와 정리 오류를 모두 기록한다."""
        cell = Mock(joints=HOME, command_count=0, conveyor_pending=True)
        cell.remove_part.return_value = False
        with patch("automation.conveyor.install_belt"), patch("automation.conveyor.track",
                                                                side_effect=ObservationError("촬영 누락")):
            outcome = run_cycle(cell, Settings(conveyor_speed=15), Mock())
        self.assertIn("촬영 누락", outcome["reason"])
        self.assertIn("제거 실패", outcome["recovery_reason"])
        self.assertTrue(cell.conveyor_pending)
        self.assertEqual(outcome["result"], "INCOMPLETE")
