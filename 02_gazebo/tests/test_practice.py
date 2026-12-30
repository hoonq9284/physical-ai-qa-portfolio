"""입력한 실습 조건이 궤적과 가상 부품에 반영되고 측정 결과와 구분되는지 검사한다."""
import json
import os
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import Mock, patch
from xml.etree import ElementTree

from PyQt5.QtWidgets import QApplication
from gz.msgs10.boolean_pb2 import Boolean
from gz.msgs10.scene_pb2 import Scene
from automation.assessment import Frame, ObservationError, check_motion
from automation.part import part_description
from automation.plan import Settings, sequence
from automation.workcell import Workcell
from services.execution_log import ExecutionLog
from services.panel import ControlPanel


class PracticeTest(unittest.TestCase):
    def test_transfer_duration(self):
        """시간만 변경할 경우 9단계 중 이송 시간 외에 좌표나 다른 동작이 바뀌면 안 된다."""
        original = sequence(Settings())
        for seconds in (0.5, 1.0, 4.0, 5.0):
            changed = sequence(Settings(transfer_seconds=seconds))
            expected = [(stage, target, seconds if stage == "이송" else duration)
                        for stage, target, duration in original]
            self.assertEqual(changed, expected)

    def test_bounds(self):
        """소수 입력의 정밀도, 부호, 상한과 잘못된 자료형을 서버에서 검사한다."""
        for options in (dict(transfer_seconds=0.45), dict(transfer_seconds=5.1),
                        dict(transfer_seconds=1.25), dict(mass_grams=0), dict(mass_grams=1001),
                        dict(friction_coefficient=float("nan")), dict(friction_coefficient=0),
                        dict(friction_coefficient=True), dict(friction_coefficient=0.099)):
            with self.subTest(options=options), self.assertRaises(ValueError):
                Settings(**options)

    def test_part_properties(self):
        """질량을 세 배로 바꾸면 관성도 세 배가 되고 두 접선 방향에 같은 마찰계수가 들어간다."""
        with TemporaryDirectory() as directory:
            world = Path(directory) / "workcell.sdf"
            world.write_text("""<sdf><world><model name="orange_part"><pose/><link>
                <inertial><mass>0.2</mass><inertia><ixx>2</ixx><iyy>3</iyy><izz>4</izz></inertia></inertial>
                <collision/></link></model></world></sdf>""")
            settings = Settings(mass_grams=600, friction_coefficient=0.25)
            part = ElementTree.fromstring(part_description("test_part", settings, world))
        self.assertEqual(part.find("model").get("name"), "test_part")
        self.assertAlmostEqual(float(part.findtext(".//mass")), 0.6)
        for name, expected in (("ixx", 6), ("iyy", 9), ("izz", 12), ("mu", 0.25), ("mu2", 0.25)):
            self.assertAlmostEqual(float(part.findtext(".//" + name)), expected)

    def test_create_failure(self):
        """부품 생성 실패 시 이전 부품을 삭제하지 않고 잘못된 조건으로 시험하지 않는다."""
        with patch("automation.workcell.GazeboNode"):
            cell = Workcell(Mock())
        cell.configure_part(Settings())
        cell.gazebo.request.assert_not_called()
        cell.gazebo.request.return_value = (False, None)
        with patch("automation.workcell.part_description", return_value="<sdf/>"), \
                self.assertRaises(ObservationError):
            cell.configure_part(Settings(mass_grams=300))
        cell.gazebo.request.assert_called_once()
        self.assertEqual(cell.part_name, "orange_part")
        self.assertEqual(cell.part_properties, (200, 1.0))

    def test_cleanup_before_retry(self):
        """두 제거가 실패하면 기존 설정을 다시 요청해도 정리 전에는 이송을 허용하지 않는다."""
        with patch("automation.workcell.GazeboNode"):
            cell = Workcell(Mock())
        both = Scene()
        for name in ("orange_part", "orange_part_alt"):
            both.model.add(name=name)
        original = Scene()
        original.model.add(name="orange_part")
        success = (True, Boolean(data=True))
        failure = (False, None)
        cell.gazebo.request.side_effect = [
            success, (True, original), (True, both),  # 생성 직후 한 프레임 늦게 새 부품이 보인다.
            failure, (True, both), failure,           # 기존·새 부품 제거 모두 실패
            (True, both), failure,                   # 같은 설정으로 복구해도 정리가 먼저다
            (True, both), success, (True, both), (True, original),  # 제거 반영 확인
        ]
        with patch("automation.workcell.part_description", return_value="<sdf/>"):
            for settings in (Settings(mass_grams=300), Settings()):
                with self.assertRaisesRegex(ObservationError, "새 부품 정리 실패"):
                    cell.configure_part(settings)
                self.assertIsNotNone(cell.pending_replacement)
            cell.configure_part(Settings())
        removals = [call.args[1].name for call in cell.gazebo.request.call_args_list
                    if call.args[0].endswith("/remove/blocking")]
        self.assertEqual(removals, ["orange_part"] + ["orange_part_alt"] * 3)
        self.assertIsNone(cell.pending_replacement)
        self.assertEqual(cell.part_name, "orange_part")
        self.assertEqual(cell.part_properties, (200, 1.0))

    def test_remove_response_lost(self):
        """실제로 교체되었지만 응답만 유실됐다면 남은 한 개를 지우지 않는다."""
        with patch("automation.workcell.GazeboNode"):
            cell = Workcell(Mock())
        remaining = Scene()
        remaining.model.add(name="orange_part_alt")
        cell.gazebo.request.side_effect = [
            (True, Boolean(data=True)), (True, remaining), (False, None), (True, remaining)]
        with patch("automation.workcell.part_description", return_value="<sdf/>"), \
                patch("automation.workcell.rclpy.spin_once",
                      side_effect=lambda *args, **kwargs: setattr(cell, "pose_time", 1)):
            with self.assertRaisesRegex(ObservationError, "이번 시험 중단"):
                cell.configure_part(Settings(mass_grams=300))
        self.assertEqual(cell.gazebo.request.call_count, 4)
        self.assertEqual(cell.part_name, "orange_part_alt")
        self.assertEqual(cell.part_properties, (300, 1.0))
        self.assertIsNone(cell.pending_replacement)

    def test_pose_timeout_after_lost_removal_response(self):
        """제거 응답 유실과 위치 수신 지연이 겹쳐도 다음 시험에서 유일한 부품을 지우지 않는다."""
        with patch("automation.workcell.GazeboNode"):
            cell = Workcell(Mock())
        remaining = Scene()
        remaining.model.add(name="orange_part_alt")
        cell.pending_replacement = ("orange_part_alt", (300, 1.0))
        cell.gazebo.request.return_value = (True, remaining)
        with patch("automation.workcell.rclpy.spin_once"), \
                patch("automation.workcell.time.monotonic", side_effect=[0, 3]), \
                self.assertRaisesRegex(ObservationError, "위치 수신 시간 초과"):
            cell.configure_part(Settings(mass_grams=300))
        self.assertEqual(cell.part_name, "orange_part_alt")
        self.assertIsNone(cell.pending_replacement)
        # 위치 수신이 돌아오고 같은 설정으로 재요청하면 추가 제거·생성이 없어야 한다.
        cell.pose_time = 1
        cell.configure_part(Settings(mass_grams=300))
        cell.gazebo.request.assert_called_once()

    def test_creation_not_visible(self):
        """생성이 확인되지 않은 채 시간이 지나면 기존 부품을 지우지 않는다."""
        with patch("automation.workcell.GazeboNode"):
            cell = Workcell(Mock())
        cell.gazebo.request.side_effect = [(True, Boolean(data=True)), (True, Scene())]
        with patch("automation.workcell.part_description", return_value="<sdf/>"), \
                patch("automation.workcell.time.monotonic", side_effect=[0, 2]), \
                self.assertRaisesRegex(ObservationError, "갱신 시간 초과"):
            cell.configure_part(Settings(mass_grams=300))
        self.assertIsNotNone(cell.pending_replacement)
        self.assertEqual(cell.gazebo.request.call_count, 2)

    def test_cleanup_requires_scene(self):
        """목록 조회에 실패하거나 두 부품이 모두 없으면 제거·생성 명령을 보내지 않는다."""
        with patch("automation.workcell.GazeboNode"):
            cell = Workcell(Mock())
        cell.pending_replacement = ("orange_part_alt", (300, 1.0))
        cell.gazebo.request.side_effect = [(False, None), (True, Scene())]
        for reason in ("목록 확인 실패", "부품 없음"):
            with self.assertRaisesRegex(ObservationError, reason):
                cell.configure_part(Settings())
            self.assertIsNotNone(cell.pending_replacement)
        self.assertEqual(cell.gazebo.request.call_count, 2)

    def test_measure_transfer_only(self):
        """상승 때의 오차가 커도 이송 구간의 최댓값은 이송 표본에서만 구한다."""
        metrics = {"max_slip_mm": 6}
        frames = [Frame(t, (offset, 0, 965), (0, -26, 980), (0, 26, 980))
                  for t, offset in [(0, 1), (0.1, 3), (0.2, 0)]]
        self.assertIsNone(check_motion("이송", frames, Settings(), 780, metrics))
        self.assertEqual(metrics["transfer_peak_offset_mm"], 3)
        self.assertEqual(metrics["max_slip_mm"], 6)

    def test_panel_request(self):
        """화면은 이론상 필요한 힘만 보여 주고, 실제 제어기로는 위치와 실습 조건만 보낸다."""
        os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
        application = QApplication.instance() or QApplication([])
        log = ExecutionLog()
        panel = ControlPanel(Mock(), log)
        panel.timer.stop()
        self.addCleanup(panel.close)
        self.addCleanup(log.close)
        panel.fields["mass_grams"].setValue(400)
        panel.fields["friction_coefficient"].setValue(0.2)
        panel.fields["transfer_seconds"].setValue(1.2)
        self.assertIn("19.62 N", panel.force.text())
        panel.submit()
        sent = json.loads(panel.publisher.publish.call_args.args[0].data)
        self.assertEqual(Settings(**sent["settings"]), Settings(
            mass_grams=400, friction_coefficient=0.2, transfer_seconds=1.2))
