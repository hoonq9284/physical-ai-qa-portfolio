"""화면과 터미널에서 같은 작업대에 명령을 보낼 때의 접수, 거절, 종료 처리를 검증한다."""
import json
import os
import unittest
from unittest.mock import Mock, patch

from PyQt5.QtWidgets import QApplication
from std_msgs.msg import String

from automation.cli import run
from automation.plan import Settings
from services.execution_log import ExecutionLog
from services.joints import HOME, make_trajectory
from services.panel import ControlPanel
from services.runner import Runner


def message(**data):
    return String(data=json.dumps(data))


class RunnerTest(unittest.TestCase):
    def setUp(self):
        with patch("services.runner.Workcell"):
            self.runner = Runner(Mock())
        self.runner.cell.ready.return_value = True
        self.runner.cell.fence_pending = False
        self.runner.cell.conveyor_pending = False
        self.runner.cell.latest_frame.return_value.seconds = 2
        self.runner.send = Mock()
        self.command = make_trajectory(HOME, HOME)
        self.command.header.frame_id = "panel"
        self.request = message(token="cli", settings={"repeats": 3})

    def test_automatic_blocks_manual(self):
        """요청이 접수된 직후라도 수동 입력을 차단하고 해당 화면에 사유를 회신한다."""
        self.runner.request(self.request)
        self.runner.manual(self.command)
        self.runner.cell.commands.publish.assert_not_called()
        event = self.runner.send.call_args.args[0]
        self.assertEqual((event["event"], event["source"], event["token"]), ("rejected", "manual", "panel"))
        self.assertIn("자동", event["reason"])

    def test_unconfirmed_belt_removal(self):
        """이전 컨베이어가 남아 있을 수 있으면 수동과 자동 요청 모두 실행하지 않는다."""
        self.runner.cell.conveyor_pending = True
        self.runner.manual(self.command)
        self.runner.request(self.request)
        self.runner.cell.commands.publish.assert_not_called()
        self.assertIsNone(self.runner.pending)
        self.assertEqual(self.runner.send.call_count, 2)
        for call in self.runner.send.call_args_list:
            self.assertIn("컨베이어", call.args[0]["reason"])

    def test_manual_blocks_overlap(self):
        """수동 이동과 안정화 도중 다른 수동·자동 명령이 끼어들 수 없다."""
        self.runner.manual(self.command)
        self.assertFalse(self.command.header.frame_id)
        self.runner.manual(make_trajectory(HOME, HOME))
        self.runner.request(self.request)
        self.runner.cell.commands.publish.assert_called_once()
        self.assertIsNone(self.runner.pending)
        self.assertEqual([call.args[0]["event"] for call in self.runner.send.call_args_list],
                         ["rejected", "rejected"])
        self.runner.cell.latest_frame.return_value.seconds = 4
        self.runner.request(self.request)
        self.assertIsNotNone(self.runner.pending)

    def test_invalid_manual(self):
        """외부 발행자가 보낸 관절 순서, 점 개수, 위치, 시간 오류는 전달 전에 거절한다."""
        for case in ("name", "empty", "multiple", "angle", "finger", "nan", "duration", "velocity"):
            with self.subTest(case=case):
                command = make_trajectory(HOME, HOME)
                point = command.points[0]
                if case == "name":
                    command.joint_names.reverse()
                elif case == "empty":
                    command.points.clear()
                elif case == "multiple":
                    command.points.append(point)
                elif case == "angle":
                    point.positions[0] = 5
                elif case == "finger":
                    point.positions[-1] = 0.07
                elif case == "nan":
                    point.positions[1] = float("nan")
                elif case == "duration":
                    point.time_from_start.sec = 0
                else:
                    point.velocities = [1.0] * 8
                self.runner.manual(command)
                self.runner.cell.commands.publish.assert_not_called()
                self.assertEqual(self.runner.send.call_args.args[0]["event"], "rejected")

    def test_disconnected(self):
        """제어기 연결이 없으면 두 종류의 요청 모두 거절된다."""
        self.runner.cell.ready.return_value = False
        self.runner.manual(self.command)
        self.runner.request(self.request)
        self.assertEqual(self.runner.send.call_count, 2)
        self.runner.cell.commands.publish.assert_not_called()
        self.assertIsNone(self.runner.pending)

    def test_runner_end_after_error(self):
        """계획 실패는 한 회차만 미완료 처리하고 종료를 알린 뒤 다음 요청을 받는다."""
        self.runner.request(self.request)
        with patch("services.runner.rclpy.ok", side_effect=[True, False]), \
                patch("services.runner.rclpy.spin_once"), \
                patch("automation.cycle.sequence", side_effect=ValueError("범위 초과")):
            self.runner.run()
        events = [call.args[0] for call in self.runner.send.call_args_list]
        self.assertEqual([data["event"] for data in events], ["start", "result", "end"])
        self.assertEqual(events[1]["result"], "INCOMPLETE")
        self.assertFalse(self.runner.state["active"])


class ClientTest(unittest.TestCase):
    def test_exit_codes(self):
        """다른 요청 결과는 무시하고 내 요청의 완료, 실패, 미완료, 거절을 구분한다."""
        for outcome, code in [("PASS", 0), ("FAIL", 1), ("INCOMPLETE", 2), ("BLOCKED", 3), (None, 2)]:
            with self.subTest(outcome=outcome):
                node = Mock()
                responses = iter([message(event="state", ready=True),
                                  message(event="result", token="other", result="FAIL"),
                                  message(event="result", token="cli", result=outcome) if outcome
                                  else message(event="rejected", token="cli"),
                                  message(event="end", token="cli")])

                def deliver(node, timeout_sec):
                    node.create_subscription.call_args.args[2](next(responses))

                with patch("automation.cli.uuid4", return_value=Mock(hex="cli")), \
                        patch("automation.cli.rclpy.spin_once", side_effect=deliver), patch("builtins.print"):
                    self.assertEqual(run(node, Settings()), code)


class PanelTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
        cls.application = QApplication.instance() or QApplication([])

    def setUp(self):
        self.log = ExecutionLog()
        self.panel = ControlPanel(Mock(), self.log)
        self.panel.timer.stop()
        self.addCleanup(self.log.close)
        self.addCleanup(self.panel.close)

    def test_fence_request_and_blocked_result(self):
        """미리보기 선택 대신 펜스 높이만 보내고 차단과 실제 전송 건수를 분리해 표시한다."""
        panel = self.panel
        panel.paths.fence.setValue(300)
        panel.submit_path()
        command = json.loads(panel.publisher.publish.call_args.args[0].data)
        self.assertEqual(command["settings"], dict(vision_guided=True, part_angle=30, fence_height=300))
        state = dict(active=True, settings=command["settings"], stage="경로 계획", number=1, total=1)
        panel.receive(message(event="start", **state))
        self.assertTrue(panel.paths.running)
        metrics = dict(command_count=0, planning=dict(candidates=[dict(blocked_stage="하강")]*3))
        panel.receive(message(event="result", result="BLOCKED", metrics=metrics, reason="차단", **state))
        panel.receive(message(event="end", active=False))
        self.assertFalse(panel.paths.running)
        self.assertIn("명령 0건", panel.paths.outcome.text())
        self.assertIn("하강", panel.paths.outcome.text())
        self.assertIn("차단 1회", panel.status.text())

    def test_manual_rejected(self):
        """거절된 화면의 이동 대기만 취소하고 자동 요청과 다른 화면 상태는 건드리지 않는다."""
        self.panel.pending = "cli"
        self.panel.manual.request_token = "panel"
        self.panel.manual.sent_target = HOME
        for token in ("other", "panel"):
            self.panel.receive(message(event="rejected", source="manual", token=token, reason="자동 실행 중"))
            self.assertEqual(self.panel.manual.sent_target is None, token == "panel")
        self.assertEqual(self.panel.pending, "cli")
        self.assertEqual(self.panel.manual.rejection, "자동 실행 중")
        self.assertIn("rejected", self.log.output.toPlainText())

    def test_conveyor_presets(self):
        """실습 조건은 화면만 설정한다. 과보상은 조기 접촉으로 표시하고, 시작 전에는 명령을 보내지 않는다."""
        belt = self.panel.conveyor
        belt.update_controls(True)
        for number, delay, compensation, preview in (
                (5, 500, 0, "7.50 mm 통과"), (6, 500, 500, "파지선과 일치"),
                (7, 500, 200, "4.50 mm 통과"), (8, 200, 500, "4.50 mm 전")):
            with self.subTest(number=number):
                belt.presets[number].click()
                self.assertIn(preview, belt.preview.text())
                self.assertEqual(belt.fields["grip_delay_ms"].value(), delay)
                self.assertEqual(belt.fields["grip_compensation_ms"].value(), compensation)
        self.panel.publisher.publish.assert_not_called()
        belt.execute.click()
        command = json.loads(self.panel.publisher.publish.call_args.args[0].data)
        self.assertEqual(command["settings"]["grip_compensation_ms"], 500)
        self.assertTrue(all(not button.isEnabled() for button in belt.presets.values()))

    def test_conveyor_result(self):
        """파지 지연 조건을 그대로 전송하고, 실패 시 미측정 배치 오차를 0으로 채우지 않는다."""
        panel = self.panel
        belt = panel.conveyor
        belt.update_controls(True)
        belt.fields["grip_delay_ms"].setValue(500)
        belt.execute.click()
        self.assertFalse(belt.execute.isEnabled())
        command = json.loads(panel.publisher.publish.call_args.args[0].data)
        self.assertEqual(command["settings"], dict(pick_x=515, pick_y=150, conveyor_speed=15,
                                                    grip_delay_ms=500, grip_compensation_ms=0, repeats=1))
        state = dict(**command, active=True, stage="파지", number=1, total=1)
        panel.receive(message(event="start", **state))
        details = dict(speed_mm_s=15, delay_ms=500, compensation_ms=0, measured_speed_mm_s=15, sample_count=21,
                       first_x_mm=676, last_x_mm=601, last_seconds=5, arrival_seconds=10.7,
                       close_seconds=10.4, contact_error_mm=7.8, timing_error_ms=548)
        panel.receive(message(event="result", result="FAIL", reason="접촉 시 중심 오차 3mm 초과",
                              metrics=dict(command_count=6, conveyor=details), **state))
        panel.receive(message(event="end", active=False))
        self.assertIn("7.80 mm", panel.note.text())
        self.assertIn("보상 0 ms", panel.note.text())
        self.assertIn("548 ms 늦게", belt.contact_time.text())
        self.assertEqual(belt.values["error_mm"].text(), "—")
        self.assertIn("500 ms", belt.status.text())
        self.assertIn("5.40초", belt.tracking.text())
        self.assertIn("FAIL", belt.status.text())
        self.assertEqual(panel.fields["pick_x"].value(), Settings().pick_x)
        panel.receive(message(event="start", **dict(state, token="next")))
        self.assertEqual(belt.values["contact_error_mm"].text(), "—")
        self.assertEqual(belt.contact_time.text(), "")

    def test_vision_mode_request(self):
        """두 모드를 오가도 비전 전용 각도는 지정 좌표 요청에 섞이지 않고 다시 선택하면 복원된다."""
        panel = self.panel
        panel.vision_mode.click()
        self.assertTrue(panel.angle_editor.isEnabled())
        self.assertEqual(panel.fields["part_angle"].value(), 30)
        panel.fields["part_angle"].setValue(135)
        panel.fixed_mode.click()
        self.assertFalse(panel.angle_editor.isEnabled())
        self.assertEqual(panel.fields["part_angle"].value(), 0)
        panel.vision_mode.click()
        panel.submit()
        sent = json.loads(panel.publisher.publish.call_args.args[0].data)
        self.assertEqual(Settings(**sent["settings"]), Settings(vision_guided=True, part_angle=135))

    def test_vision_rounds(self):
        """선택한 회차에만 해당하는 관측치를 표시하고 미측정 회차에 이전 결과를 복사하지 않는다."""
        panel = self.panel
        state = dict(active=True, settings=dict(vision_guided=True, part_angle=135),
                     stage="카메라 인식", number=1, total=2)
        panel.receive(message(event="start", **state))
        vision = dict(point_count=432, estimated_top_mm=[520, 220, 60], reference_angle_deg=135,
                      estimated_angle_deg=135, target_angle_deg=-45, position_error_mm=0.2,
                      target_position_error_mm=0, target_angle_error_deg=0, angle_error_deg=0)
        panel.receive(message(event="measurement", vision=vision, **state))
        self.assertIn("실제 —", panel.observation.text())
        vision.update(actual_angle_deg=-44.9, control_angle_error_deg=0.1, control_position_error_mm=0.2)
        panel.receive(message(event="result", result="FAIL", reason="파지 실패",
                              metrics=dict(vision=vision), **state))
        self.assertIn("실제 -44.90°", panel.observation.text())
        state["number"] = 2
        panel.receive(message(event="measurement", vision=vision, **state))
        self.assertIn("2회", panel.observation.text())
        panel.select_round(0, 0)
        self.assertIn("1회", panel.observation.text())
        panel.execution_log.select(None)
        panel.receive(message(event="result", result="INCOMPLETE", reason="점군 누락", metrics={}, **state))
        self.assertIn("측정값 없음", panel.observation.text())
        panel.table.setCurrentCell(0, 0)
        self.assertIn("목표 -45.00°", panel.observation.text())
        self.assertIn("제어 오차 0.20 mm", panel.note.text())

    def test_recovery_details(self):
        """회차가 종료되어도 판정 근거에는 최초 실패와 복구 중단이 모두 남는다."""
        state = dict(active=True, settings={}, stage="파지", number=1, total=1)
        self.panel.receive(message(event="start", **state))
        self.panel.receive(message(event="result", result="FAIL", reason="파지 실패",
                                   recovery_reason="복구 후퇴 오류", metrics={}, **state))
        self.panel.receive(message(event="end", active=False))
        self.assertIn("파지 실패", self.panel.note.text())
        self.assertIn("복구 후퇴 오류", self.panel.note.text())
        self.assertFalse(self.panel.active)
