"""실패 직후 자동으로 실행하는 움직임과 결과 이벤트의 우선순위를 검증한다."""
import unittest
from unittest.mock import Mock, patch

from automation.assessment import Frame, ObservationError
from automation.cycle import run_cycle
from automation.plan import Settings, sequence, vertical_pose
from services.joints import HOME


def frame(seconds, height=780, offset=0):
    return Frame(seconds, (492 + offset, 133, height), (492, 102, height + 15),
                 (492, 164, height + 15))


class CycleTest(unittest.TestCase):
    def setUp(self):
        self.cell = Mock(joints=HOME)
        self.cell.prepare.return_value = frame(0)
        self.cell.latest_frame.return_value = frame(3)
        self.report = Mock()
        self.targets = []
        self.cell.move.side_effect = self.move

    def move(self, target, seconds, holding=False):
        self.targets.append((target, holding))
        self.cell.joints = target
        return [frame(1), frame(1.1)]

    def run_grip_failure(self):
        # 파지 폭 실측 50mm. 이후에 정상 이송 목표를 하나라도 실행하면 순서 검사가 실패한다.
        with patch("automation.cycle.sequence", return_value=sequence(Settings())[2:3]):
            return run_cycle(self.cell, Settings(), self.report)

    def test_grip_failure_recovery(self):
        """파지 실패 후 열기, 후퇴, 초기 자세의 실측 로그가 각각 남아야 반복할 수 있다."""
        result = self.run_grip_failure()
        self.assertEqual(result["result"], "FAIL")
        self.assertFalse(result["stop"])
        self.assertIsNone(result["recovery_reason"])
        self.assertEqual(self.targets[-1], (HOME, False))
        self.assertEqual([call.args[0] for call in self.report.call_args_list if len(call.args) == 3],
                         ["파지", "복구 해제", "복구 후퇴", "복구 복귀"])

    def test_observation_lost_in_recovery(self):
        """후퇴 관측이 끊겨도 최초 파지 실패를 유지하고 더 이상 움직이지 않는다."""
        self.cell.move.side_effect = [[frame(0), frame(0.1)], [frame(1), frame(1.1)],
                                      ObservationError("관측 중단")]
        # 해제 목표를 충족한 시점의 관절값으로 후퇴까지 진입한다.
        self.cell.joints = (*sequence(Settings())[2][1][:6], 68)
        with patch("automation.cycle.check_joints", return_value=None):
            result = self.run_grip_failure()
        self.assertTrue(result["stop"])
        self.assertEqual(result["result"], "FAIL")
        self.assertIn("파지", result["reason"])
        self.assertIn("복구 후퇴 · 관측 중단", result["recovery_reason"])
        self.assertEqual(self.cell.move.call_count, 3)

    def test_home_missed(self):
        """초기 자세에서 관절 하나가 1도 벗어나면 다음 회차를 시작하지 않는다."""
        def miss_home(target, seconds, holding=False):
            samples = self.move(target, seconds, holding)
            if target == HOME:
                self.cell.joints = (1, *HOME[1:])
            return samples
        self.cell.move.side_effect = miss_home
        result = self.run_grip_failure()
        self.assertTrue(result["stop"])
        self.assertIn("복구 복귀", result["recovery_reason"])
        self.assertEqual(result["metrics"]["home_error_deg"], 1)

    def test_no_blind_opening_after_interrupted_recovery(self):
        """부품이 들린 채 복구가 중단되면 재실행으로도 손가락을 열거나 부품을 재배치하지 않는다."""
        self.cell.joints = vertical_pose(520, -170, 980, 40, 26.57)
        self.cell.latest_frame.return_value = frame(3, height=964)
        result = run_cycle(self.cell, Settings(vision_guided=True), self.report)
        self.assertEqual(result["result"], "INCOMPLETE")
        self.assertIn("자동 복귀 중단", result["reason"])
        self.cell.move.assert_not_called()
        self.cell.prepare.assert_not_called()

    def test_lower_before_release(self):
        """상승 중 8.5mm 밀린 부품이 여전히 공중에 있으면 닫힘을 유지한 채 내려놓는다."""
        def slip(target, seconds, holding=False):
            samples = self.move(target, seconds, holding)
            if len(self.targets) == 1:
                return [frame(1, 965), frame(1.1, 965, 8.5)]
            return samples
        self.cell.move.side_effect = slip
        with patch("automation.cycle.sequence", return_value=sequence(Settings())[3:4]):
            result = run_cycle(self.cell, Settings(), self.report)
        self.assertEqual(result["result"], "FAIL")
        self.assertFalse(result["stop"])
        self.assertEqual(self.targets[1], (vertical_pose(492, 133, 798, 36), True))
        self.assertEqual(self.targets[2][0][-1], 68)

    def test_unconfirmed_lowering(self):
        """하강 후에도 부품이 공중이라면 열기와 다음 회차를 중지한다."""
        self.cell.move.side_effect = [[frame(1, 965), frame(1.1, 965, 8.5)], [frame(2, 965)]]
        with patch("automation.cycle.sequence", return_value=sequence(Settings())[3:4]), \
                patch("automation.cycle.check_joints", return_value=None):
            result = run_cycle(self.cell, Settings(), self.report)
        self.assertTrue(result["stop"])
        self.assertIn("자동 해제 중단", result["recovery_reason"])
        self.assertEqual(self.cell.move.call_count, 2)

    def test_planning_and_execution_exceptions(self):
        """계획 오류와 명령 생성 실패는 회차 미완료로 기록한다."""
        with patch("automation.cycle.sequence", side_effect=ValueError("계획 불가")):
            result = run_cycle(self.cell, Settings(), self.report)
        self.assertEqual(result["result"], "INCOMPLETE")
        self.assertTrue(result["stop"])
        self.cell.move.side_effect = RuntimeError("제어 오류")
        result = run_cycle(self.cell, Settings(), self.report)
        self.assertEqual(result["result"], "INCOMPLETE")
        self.assertIn("제어 오류", result["reason"])
