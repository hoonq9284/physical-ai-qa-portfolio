"""브라우저 없이도 표준 출력, 상태 조회, 회차별 로그의 정합성을 검증한다."""

import io
import json
import sys
import unittest
from contextlib import redirect_stdout
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "automation"))
sys.path.insert(0, str(ROOT / "services" / "controller"))
from drive_log import DriveLog
from web_interface import encode


def pose(linear_speed=0.0, angular_speed=0.0, age=0.005):
    return {
        "measured_linear_speed": linear_speed,
        "measured_angular_speed": angular_speed,
        "pose_age_seconds": age,
    }


class DriveLogTests(unittest.TestCase):
    def entries(self, log):
        return [json.loads(line) for line in log.raw_log.splitlines()]

    def setUp(self):
        self.output = io.StringIO()
        self.redirect = redirect_stdout(self.output)
        self.redirect.__enter__()
        self.addCleanup(self.redirect.__exit__, None, None, None)
        self.log = DriveLog("demo", 1)

    def test_same_events_in_standard_output_and_web_response(self):
        self.log.emit(0, "run_started")
        self.log.command_sent(0, "forward", 1, 0)
        self.log.crossing_entered(1, {"center_x": 1.4, "center_y": 0})
        self.log.command_sent(1, "stop", 0, 0)
        self.log.observe_pose(1.02, pose())
        self.log.crossing_exited(2.2)
        self.log.command_sent(2.2, "forward", 1, 0)
        self.log.observe_pose(2.22, pose(1))
        self.log.complete(4.7, "PASS")
        # 같은 시각의 이벤트도 순번으로 구별하며 JSON 한 줄과 조회한 객체는 모든 필드가 일치한다.
        lines = [json.loads(line) for line in self.output.getvalue().splitlines()]
        response = json.loads(encode({"raw_log": self.log.raw_log}))
        self.assertEqual(self.output.getvalue(), response["raw_log"])
        self.assertTrue(response["raw_log"].endswith("\n"))
        self.assertTrue(all("message" not in line and "kind" not in line for line in lines))
        self.assertEqual([entry["sequence"] for entry in lines], list(range(1, 10)))
        self.assertEqual(
            [entry["event"] for entry in lines],
            [
                "run_started",
                "command_sent",
                "crossing_entered",
                "command_sent",
                "stop_confirmed",
                "crossing_exited",
                "command_sent",
                "resume_confirmed",
                "run_completed",
            ],
        )

    def test_repeated_commands_and_stale_pose_are_not_confirmations(self):
        self.log.command_sent(1, "stop", 0, 0)
        self.log.observe_pose(1, pose())
        self.log.observe_pose(1.02, pose(age=0.03))
        self.log.observe_pose(1.04, pose(angular_speed=0.1))
        self.log.observe_pose(1.06, pose(linear_speed=0.1))
        self.assertEqual(len(self.entries(self.log)), 1)
        self.log.command_sent(1.08, "stop", 0, 0)
        self.log.observe_pose(1.08, pose())
        self.log.observe_pose(1.1, pose())
        self.assertEqual(len(self.entries(self.log)), 2)
        self.assertEqual(self.entries(self.log)[-1]["elapsed_seconds"], 1.08)

    def test_no_resume_without_stop_and_new_motion(self):
        self.log.command_sent(1, "stop", 0, 0)
        self.log.crossing_exited(2.2)
        self.log.command_sent(2.2, "backward", -1, 0)
        self.log.observe_pose(2.22, pose(1))
        self.assertNotIn("resume_confirmed", [entry["event"] for entry in self.entries(self.log)])

    def test_only_one_event_per_gap_and_recovery(self):
        for elapsed, age in [
            (0, 0),
            (0.02, 0.01),
            (0.04, 0.09),
            (0.06, 0.11),
            (0.08, 0.01),
            (0.19, 0.01),
        ]:
            self.log.observe_timing({"elapsed_seconds": elapsed, "pose_age_seconds": age})
        rows = self.entries(self.log)
        self.assertEqual(
            [row["event"] for row in rows], ["observation_gap", "observation_resumed", "observation_gap"]
        )
        self.assertEqual(rows[0]["cause"], "stale_pose")
        self.assertEqual(rows[0]["elapsed_seconds"], 0.04)
        self.assertEqual(rows[2]["cause"], "sampling_delay")

    def test_iteration_uses_a_new_sequence_and_preserves_previous_result(self):
        self.log.complete(3, "FAIL")
        next_log = DriveLog("demo", 2)
        next_log.command_sent(0, "turn-right", 0, -1)
        self.assertEqual(self.entries(next_log)[0]["iteration"], 2)
        self.assertEqual(self.entries(next_log)[0]["sequence"], 1)
        self.assertEqual(len(self.entries(self.log)), 1)
        self.assertEqual(self.entries(self.log)[-1]["verdict"], "FAIL")
