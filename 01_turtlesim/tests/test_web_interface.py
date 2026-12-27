"""가상 서빙 로봇을 움직이지 않고 로컬 웹 요청과 제어 대기열의 경계를 검증한다."""

import json
import sys
import unittest
from http.client import HTTPConnection
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "automation"))
sys.path.insert(0, str(ROOT / "services" / "controller"))
from web_interface import ControlServer


class RequestTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        # 사용 중인 서버와 다른 임시 포트를 운영체제가 지정한다.
        cls.server = ControlServer(("127.0.0.1", 0))
        cls.server.start()

    @classmethod
    def tearDownClass(cls):
        cls.server.shutdown()
        cls.server.server_close()

    def setUp(self):
        while not self.server.commands.empty():
            self.server.commands.get()
        # 대기열에서 꺼낸 초기화 요청을 제어기가 처리한 것으로 모의한다.
        self.server.update_snapshot({"status": "resetting"})
        self.server.update_snapshot({"status": "manual"})

    def request(self, method, path, body=None):
        connection = HTTPConnection(*self.server.server_address, timeout=2)
        try:
            headers = {"Host": "127.0.0.1:8766", "X-Lab": "motion"}
            connection.request(method, path, body=body, headers=headers)
            response = connection.getresponse()
            return response.status, json.load(response)
        finally:
            connection.close()

    def test_completed_snapshot_keeps_measurements_and_runs_keeps_every_sample(self):
        samples = [{"elapsed_seconds": i / 50} for i in range(6000)]
        report = {
            "checkpoints": [{"sample_seconds": 0.14}],
            "stopping": {"entry_seconds": 1.02, "response_seconds": 0.12, "collision_seconds": 1.26},
        }
        record = {"status": "completed", "samples": samples, "report": report}
        self.server.runs = (record,)
        self.addCleanup(setattr, self.server, "runs", ())
        self.server.update_snapshot(record)
        for _ in range(2):
            status, state = self.request("GET", "/state")
            self.assertEqual(status, 200)
            self.assertEqual(state["report"], report)
            self.assertLessEqual(len(state["samples"]), 305)
            times = [item["elapsed_seconds"] for item in state["samples"]]
            self.assertEqual(times, sorted(set(times)))
            self.assertTrue({0, 0.14, 1.02, 1.14, 1.26, 119.98}.issubset(times))
        self.assertEqual(self.request("GET", "/runs")[1]["runs"][0]["samples"], samples)
        self.assertEqual(len(record["samples"]), 6000)

    def test_completed_run_is_readable_while_commands_wait_for_pose(self):
        state = {"status": "completed", "pose_available": False, "experiment_id": "test"}
        self.server.update_snapshot(state)
        self.assertEqual(self.request("GET", "/state"), (200, state))
        self.assertEqual(self.request("POST", "/commands/run")[0], 503)
        self.assertEqual(self.request("POST", "/commands/stop")[0], 202)
        self.server.update_snapshot({**state, "pose_available": True})
        self.assertEqual(self.request("POST", "/commands/run")[0], 202)

    def test_manual_motion_requires_applied_layout_and_rejects_stale_map(self):
        layout = {"width": 8, "height": 6, "tables": []}
        self.assertEqual(self.request("POST", "/commands/forward")[0], 409)
        self.assertEqual(self.request("POST", "/commands/forward", json.dumps(layout))[0], 409)
        self.server.update_snapshot({"status": "manual", "manual_layout": layout})
        stale = {**layout, "tables": [{"x": 2, "y": 0}]}
        self.assertEqual(self.request("POST", "/commands/forward", json.dumps(stale))[0], 409)
        self.assertTrue(self.server.commands.empty())
        self.assertEqual(self.request("POST", "/commands/forward", json.dumps(layout))[0], 202)
        self.server.update_snapshot({"status": "manual", "manual_layout": None})
        self.assertEqual(self.request("POST", "/commands/forward", json.dumps(layout))[0], 409)
        self.assertEqual(self.request("POST", "/commands/stop")[0], 202)

    def test_accepted_is_not_completed(self):
        state = {"status": "manual", "manual_layout": {"width": 8, "height": 6, "tables": []}}
        self.server.update_snapshot(state)
        self.assertEqual(self.request("POST", "/commands/forward")[0], 202)
        self.assertEqual(self.request("GET", "/state"), (200, state))
        self.assertEqual(self.server.commands.get_nowait()[0], "forward")

    def test_second_run_blocked_but_stop_available(self):
        status, data = self.request("POST", "/commands/run", '{"scenario":"right","angle":45}')
        self.assertEqual(status, 202)
        self.assertEqual(self.request("POST", "/commands/run")[0], 409)
        self.assertEqual(self.request("POST", "/commands/stop")[0], 202)
        command, _, parameters, identifier, _ = self.server.commands.get_nowait()
        self.assertEqual((command, parameters["angle"], identifier), ("run", 45, data["experiment_id"]))
        self.assertEqual(self.server.commands.get_nowait()[0], "stop")

    def test_invalid_requests_leave_queue_empty(self):
        for body in ('{"repetitions":101}', '{"scenario":"forward","distance":-1}', "null", "{"):
            self.assertEqual(self.request("POST", "/commands/run", body)[0], 400)
        self.assertTrue(self.server.commands.empty())

    def test_wait_for_pose(self):
        self.server.update_snapshot({"status": "waiting"})
        self.assertEqual(self.request("POST", "/commands/run")[0], 503)
        self.assertTrue(self.server.commands.empty())

    def test_preview_never_starts_robot_and_blocked_goal_is_rejected(self):
        status, plan = self.request("POST", "/plan", '{"scenario":"delivery"}')
        self.assertEqual(status, 200)
        self.assertGreater(len(plan["path"]), 2)
        for endpoint in ("/plan", "/commands/run"):
            status, _ = self.request(
                "POST", endpoint, '{"scenario":"delivery","target_x":2,"target_y":2.3}'
            )
            self.assertEqual(status, 400)
        self.assertTrue(self.server.commands.empty())

    def test_manual_reset_accepts_validated_layout_only(self):
        self.assertEqual(
            self.request("POST", "/commands/reset", '{"width":8,"height":6,"tables":[]}')[0], 202
        )
        self.assertEqual(self.server.commands.get_nowait()[2]["width"], 8)
        self.assertEqual(self.request("POST", "/commands/reset", '{"tables":[]}')[0], 400)

    def test_random_preview_returns_candidates_without_committing_target(self):
        body = '{"scenario":"delivery","random_table":true,"repetitions":3}'
        status, preview = self.request("POST", "/plan", body)
        self.assertEqual(status, 200)
        self.assertEqual(preview, {"eligible_count": 6})
        self.assertTrue(self.server.commands.empty())
        self.assertEqual(self.request("POST", "/commands/run", body)[0], 202)
        _, _, parameters, _, plans = self.server.commands.get_nowait()
        self.assertNotIn("target_x", parameters)
        self.assertEqual(len(plans), preview["eligible_count"])

    def test_previous_snapshot_cannot_unlock_queued_run(self):
        self.assertEqual(self.request("POST", "/commands/run")[0], 202)
        self.server.update_snapshot({"status": "manual"})
        self.assertEqual(self.request("POST", "/commands/run")[0], 409)
        self.assertEqual(self.request("POST", "/commands/stop")[0], 202)
        self.server.update_snapshot({"status": "resetting"})
        self.assertEqual(self.request("POST", "/commands/reset")[0], 409)
        self.server.update_snapshot({"status": "stopped"})
        self.assertEqual(self.request("POST", "/commands/run")[0], 202)
