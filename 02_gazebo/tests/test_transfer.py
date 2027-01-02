"""같은 입력으로 계획 환경의 충돌 판정과 실제 제어기로 보낼 관절 명령을 따로 검사한다."""
import unittest
from math import radians
from unittest.mock import Mock, patch
from xml.etree import ElementTree

from automation.assessment import Frame, ObservationError
from automation.cycle import run_cycle
from automation.plan import GraspTarget, Settings
from automation.transfer import check_crossing, fence_description, plan_cycle, timed_path, transfer_command
from services.joints import HOME

GRASP = GraspTarget(492, 133, 795, 30)


def scenario(height):
    return Settings(vision_guided=True, part_angle=30, fence_height=height)


class TransferTests(unittest.TestCase):
    def test_pick_lowest_candidate_and_send_trajectory(self):
        """실제 MoveIt 계획 결과를 사용한다. 단일 도착 목표로 대체하거나 손가락이 벌어지면 실패한다."""
        for height, increase in ((150, 0), (190, 30), (220, 60)):
            with self.subTest(height=height):
                metrics = {}
                steps, path = plan_cycle(scenario(height), GRASP, metrics)
                self.assertEqual(metrics["selected_increase_mm"], increase)
                self.assertGreaterEqual(metrics["waypoint_count"], 2)
                targets = {stage: target for stage, target, _ in steps}
                current = (*targets["상승"][:6], 40)
                command = transfer_command(current, path, targets["이송"], 3.4)
                self.assertEqual(len(command.points), 201)
                stamps = [p.time_from_start.sec*10**9 + p.time_from_start.nanosec for p in command.points]
                self.assertEqual((stamps[0], stamps[-1]), (0, 3400000000))
                self.assertTrue(all(a < b for a, b in zip(stamps, stamps[1:])))
                self.assertTrue(all(list(p.positions[6:]) == [0.018, 0.018] for p in command.points))
                self.assertAlmostEqual(command.points[-1].positions[0], radians(targets["이송"][0]), places=5)
                with self.assertRaises(ObservationError):
                    transfer_command(HOME, path, targets["이송"], 3.4)

    def test_block_before_sending_any_command(self):
        """300mm에서는 준비·카메라만 허용한다. 이동이나 펜스 생성 요청이 한 번이라도 나가면 실패한다."""
        cell = Mock(joints=HOME, command_count=0, fence_pending=False)
        cell.capture.return_value = (Mock(), Mock())
        with patch("automation.cycle.estimate_surface"), patch("automation.cycle.camera_target", return_value=GRASP), \
                patch("automation.cycle.assess_camera", return_value=({}, None)):
            outcome = run_cycle(cell, scenario(300), Mock())
        self.assertEqual(outcome["result"], "BLOCKED")
        self.assertEqual(outcome["metrics"]["command_count"], 0)
        self.assertEqual(len(outcome["metrics"]["planning"]["candidates"]), 3)
        self.assertIsNone(outcome["metrics"]["planning"]["selected_increase_mm"])
        cell.move.assert_not_called()
        cell.install_fence.assert_not_called()

    def test_margin_is_used_for_planning_only(self):
        """240mm는 미리보기에서 +60mm가 통과하지만 10mm 여유를 더한 실행에서는 차단한다."""
        metrics = {}
        self.assertIsNone(plan_cycle(scenario(240), GRASP, metrics))
        model = ElementTree.fromstring(fence_description(240)).find("model")
        for kind in ("visual", "collision"):
            size = model.findtext(f"link/{kind}/geometry/box/size")
            self.assertEqual(list(map(float, size.split())), [0.18, 0.012, 0.24])
        self.assertEqual(list(map(float, model.findtext("pose").split()[:3])), [0.53, -0.014, 0.87])

    def test_initial_pose_required(self):
        """수동 조작 직후에는 충돌 검사를 거치지 않은 복귀 명령조차 전송하지 않는다."""
        cell = Mock(joints=(30, *HOME[1:]), command_count=0, fence_pending=False)
        outcome = run_cycle(cell, scenario(190), Mock())
        self.assertEqual(outcome["result"], "INCOMPLETE")
        cell.move.assert_not_called()

    def test_failure_in_motion_does_not_skip_fence_cleanup(self):
        """계획 직후의 관측 실패를 재현한다. 검증되지 않은 자동 복구 없이 펜스만 정리한다."""
        cell = Mock(joints=HOME, command_count=0, fence_pending=False)
        cell.capture.return_value = (Mock(), Mock())
        cell.install_fence.side_effect = lambda _: setattr(cell, "fence_pending", True)
        cell.move.side_effect = ObservationError("관측 누락")
        with patch("automation.cycle.estimate_surface"), patch("automation.cycle.camera_target", return_value=GRASP), \
                patch("automation.cycle.assess_camera", return_value=({}, None)):
            outcome = run_cycle(cell, scenario(190), Mock())
        self.assertEqual(outcome["result"], "INCOMPLETE")
        self.assertIn("관측 누락", outcome["reason"])
        cell.move.assert_called_once()
        cell.remove_fence.assert_called_once()

    def test_invalid_solution_is_not_executed(self):
        """빈 해나 잘못된 관절값은 충돌 차단 성공과 구분하여 관측 오류로 처리한다."""
        for points in ([], [[0]*6], [[0]*6, [float("nan")]*6], [[0]*6, [1]*6]):
            with self.assertRaises(ObservationError):
                timed_path(points, HOME, HOME)

    def test_crossing_requires_an_observation_above_fence(self):
        """횡단 구간 밖의 표본으로 수직 여유를 계산하면 안 된다."""
        planning = dict(fence_height_mm=220)
        outside = Frame(0, (530, 133, 780), (), (), 30)
        above = Frame(1, (530, -14, 1025), (), (), 30)
        self.assertIsNone(check_crossing([outside, above], planning))
        self.assertEqual(planning["measured_clearance_mm"], 25)
        with self.assertRaises(ObservationError):
            check_crossing([outside], planning)

    def test_unsampled_crossing_cannot_establish_clearance(self):
        """20ms 사이에 펜스 양쪽을 지나쳐도 위에 있는 동안 관측한 표본이 없으면 판정을 보류한다."""
        planning = dict(fence_height_mm=220)
        # 펜스는 Y -20~-8mm를 차지한다. 양쪽의 높이가 충분해도 중간 높이를 추측하지 않는다.
        before = Frame(1.00, (530, -4, 1025), (), (), 30)
        after = Frame(1.02, (530, -24, 1025), (), (), 30)
        with self.assertRaises(ObservationError):
            check_crossing([before, after], planning)
        self.assertNotIn("measured_clearance_mm", planning)

    def test_fence_options(self):
        """기존 기본 설정은 펜스가 꺼져 있다. 활성화하려면 카메라와 유효한 정수 높이가 필요하다."""
        self.assertEqual(Settings().fence_height, 0)
        with self.assertRaises(ValueError):
            Settings(fence_height=190)
        for invalid in (99, 321, 190.5, True):
            with self.assertRaises(ValueError):
                scenario(invalid)
