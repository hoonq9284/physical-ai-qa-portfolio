"""제어 명령을 보내지 않고 측정값·판정 경계·역기구학을 검증한다."""
from dataclasses import replace
from itertools import product
from math import nan, radians, sin, cos
import unittest

from automation.assessment import Frame, ObservationError, check_samples, check_joints, check_motion
from automation.plan import Settings, sequence, vertical_pose
from services.joints import HOME


def sample(seconds, height=965, width=40, offset=0):
    # 기준 부품과 두 손가락 중심 간 높이 차는 15mm, 손가락 두께는 각각 12mm이다.
    half = (width + 12) / 2
    return Frame(seconds, (520 + offset, -170, height),
                 (520, -170 - half, height + 15), (520, -170 + half, height + 15))


class PlanTest(unittest.TestCase):
    def test_initial_pose(self):
        """Gazebo 초기 손가락 중심을 역계산하면 홈 자세가 나와야 한다."""
        for angle, expected in zip(vertical_pose(491.9, 133.3, 1150.4, 80), HOME):
            self.assertAlmostEqual(angle, expected)

    def test_workspace_corners(self):
        """두 구역의 각 모서리에서 관절 목표를 다시 좌표로 환산해 XYZ와 방향을 검증한다."""
        for x, y, height in product((490, 520), (-220, -100, 100, 220), (795, 798, 980)):
            base, shoulder, elbow, first, second, third = map(radians, vertical_pose(x, y, height, 36)[:6])
            reach = 425*cos(shoulder) + 392.2*cos(shoulder + elbow) + 99.7
            self.assertAlmostEqual(reach*cos(base) - 133.3*sin(base), x)
            self.assertAlmostEqual(reach*sin(base) + 133.3*cos(base), y)
            self.assertAlmostEqual(725.4 - 425*sin(shoulder) - 392.2*sin(shoulder + elbow), height)
            self.assertAlmostEqual(shoulder + elbow + first, radians(-90))
            self.assertAlmostEqual(second, radians(-90))
            self.assertAlmostEqual(base, third)

    def test_reject_unreachable(self):
        """베이스 내부와 최대 길이 밖의 요청에 대한 해를 임의로 만들지 않는다."""
        for x in (10, 1400):
            with self.assertRaises(ValueError):
                vertical_pose(x, 0, 795, 36)

    def test_request_limits(self):
        """반복 횟수, 좌표 범위, 숫자 타입을 실행 전에 검사한다."""
        for options in (dict(repeats=0), dict(repeats=11), dict(place_y=100),
                        dict(pick_x=489), dict(grip_width=61), dict(repeats=True)):
            with self.assertRaises(ValueError):
                Settings(**options)
        self.assertEqual(sequence(Settings(repeats=10))[-1][1], HOME)


class AssessmentTest(unittest.TestCase):
    def check(self, phase, frames):
        return check_motion(phase, frames, Settings(), 780, {})

    def test_contact_width(self):
        """부품 폭 40mm에 맞게 멈췄는지 확인한다. 지나치게 좁거나 넓어도 실패다."""
        for width in (30, 40, 50):
            reason = self.check("파지", [sample(0), sample(0.1, width=width)])
            self.assertEqual(reason is None, width == 40)

    def test_gripper_moves_alone(self):
        """손가락만 올라간 상태를 재현한다. 부품이 작업대에 남으면 상승 실패다."""
        stationary = replace(sample(0.1), part=(520, -170, 780))
        self.assertIn("상승 부족", self.check("상승", [sample(0, 780), stationary]))

    def test_lift_threshold(self):
        """175mm는 통과하지만 반올림 전 174.999mm는 실패해야 한다."""
        self.assertIsNone(self.check("상승", [sample(0, 780), sample(0.1, 955)]))
        self.assertTrue(self.check("상승", [sample(0, 780), sample(0.1, 954.999)]))

    def test_mid_transfer_drop(self):
        """종료 시 높이가 정상이어도 중간 표본에서 높이가 이탈하면 검출한다."""
        self.assertIn("높이 이탈", self.check("이송", [sample(0), sample(0.1, 940), sample(0.2)]))

    def test_relative_slip(self):
        """높이가 유지돼도 물체가 손가락에 대해 8mm 넘게 밀리면 실패한다."""
        self.assertTrue(self.check("이송", [sample(0, offset=8.01), sample(0.1)]))

    def test_three_dimensional_error(self):
        """X·Y 오차 3, 4mm의 공간 거리는 5mm다. Z 오차가 더해지면 한계를 넘는다."""
        end = replace(sample(0.1), part=(523, -166, 780))
        self.assertIsNone(self.check("해제", [sample(0, 780), end]))
        self.assertTrue(self.check("해제", [sample(0, 780), replace(end, part=(523, -166, 781))]))

    def test_drift_during_return(self):
        """복귀 중 위치가 벗어났다가 원래 자리로 돌아와도 실패로 기록한다."""
        self.assertTrue(self.check("복귀", [sample(0, 780, offset=7), sample(0.1, 780)]))

    def test_home_error(self):
        """복귀는 가장 큰 관절 오차와 그리퍼 폭을 독립적으로 판정한다."""
        for actual in ((0.21, *HOME[1:]), (*HOME[:-1], 79.7)):
            self.assertTrue(check_joints("복귀", actual, HOME, {}))

    def test_observation_boundary(self):
        """시뮬레이터의 시간 해상도인 나노초 단위로 200ms 경계값을 구분한다."""
        check_samples([sample(1.2), sample(1.4)])
        with self.assertRaises(ObservationError):
            check_samples([sample(1.2), sample(1.400000001)])

    def test_incomplete_samples(self):
        """누락, 순서 역전, 긴 공백, 유효하지 않은 좌표가 있으면 판정을 보류한다."""
        for frames in ([], [sample(0.1)], [sample(0.1), sample(0)], [sample(0), sample(0.201)],
                       [sample(0), sample(0.1, nan)]):
            with self.assertRaises(ObservationError):
                check_samples(frames)

    def test_grip_boundaries(self):
        """실측 폭 39~41mm, 중심 오차 3mm 경계와 명령 대비 접촉 여유를 따로 확인한다."""
        for width, offset, valid in [(39, 3, True), (41, 3, True), (38.99, 0, False),
                                     (41.01, 0, False), (40, 3.01, False)]:
            with self.subTest(width=width, offset=offset):
                result = self.check("파지", [sample(0), sample(0.1, width=width, offset=offset)])
                self.assertEqual(result is None, valid)
        for command, gap in [(40, 40.001), (41, 41), (39, 39.19)]:
            reason = check_motion("파지", [sample(0), sample(0.1, width=gap)],
                                  Settings(grip_width=command), 780, {})
            self.assertIn("접촉", reason)

    def test_transient_movement(self):
        """부품이 잠시 밀리거나 들렸다가 되돌아와도 이동 중 이탈을 포착한다."""
        for stage in ("접근", "하강"):
            start = replace(sample(0, 780), part=(492, 133, 780))
            moved = replace(start, seconds=0.1, part=(494, 133, 780))
            self.assertTrue(self.check(stage, [start, moved, replace(start, seconds=0.2)]))
        for stage in ("해제", "후퇴", "복귀"):
            self.assertTrue(self.check(stage, [sample(0, 780), sample(0.1, 800), sample(0.2, 780)]))
