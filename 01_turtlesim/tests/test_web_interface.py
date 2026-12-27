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
        # 화면용 경로를 간추려도 판정에 사용한 좌표와 전체 기록은 보존해야 한다.
        # 6,000개 표본으로 상태를 두 번 조회한다. 시작·끝·검사·횡단·정지·충돌 시각과 /runs 원본을 대조한다.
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
        # 완료 직후 자세 수신이 끊기면 결과 조회는 허용하고 새 주행은 막아야 한다.
        # 수신 불가 상태에서 결과 조회, 실행, 정지를 요청한다. 새 실행만 503으로 거절되고 복구 후에는 접수돼야 한다.
        state = {"status": "completed", "pose_available": False, "experiment_id": "test"}
        self.server.update_snapshot(state)
        self.assertEqual(self.request("GET", "/state"), (200, state))
        self.assertEqual(self.request("POST", "/commands/run")[0], 503)
        self.assertEqual(self.request("POST", "/commands/stop")[0], 202)
        self.server.update_snapshot({**state, "pose_available": True})
        self.assertEqual(self.request("POST", "/commands/run")[0], 202)

    def test_manual_motion_requires_applied_layout_and_rejects_stale_map(self):
        # 화면과 제어기의 매장 배치가 다르면 수동 이동을 허용하지 않는다.
        # 미설정·다른 배치·같은 배치·초기화 후 미설정 순으로 전진을 요청한다. 일치할 때만 접수하고 정지는 허용한다.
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
        # 명령 접수 응답만으로 로봇이 움직였다고 판단할 수 없다.
        # 전진을 요청하고 202 응답과 대기열의 명령을 확인한다. 제어기가 처리하기 전까지 조회 결과는 그대로여야 한다.
        state = {"status": "manual", "manual_layout": {"width": 8, "height": 6, "tables": []}}
        self.server.update_snapshot(state)
        self.assertEqual(self.request("POST", "/commands/forward")[0], 202)
        self.assertEqual(self.request("GET", "/state"), (200, state))
        self.assertEqual(self.server.commands.get_nowait()[0], "forward")

    def test_second_run_blocked_but_stop_available(self):
        # 실험을 연속 실행해 기존 주행을 덮어쓰는 상황을 막는다.
        # 우회전 45°를 요청한 직후 재실행과 정지를 요청한다. 재실행만 거절되고 첫 실험의 각도와 번호가 유지돼야 한다.
        status, data = self.request("POST", "/commands/run", '{"scenario":"right","angle":45}')
        self.assertEqual(status, 202)
        self.assertEqual(self.request("POST", "/commands/run")[0], 409)
        self.assertEqual(self.request("POST", "/commands/stop")[0], 202)
        command, _, parameters, identifier, _ = self.server.commands.get_nowait()
        self.assertEqual((command, parameters["angle"], identifier), ("run", 45, data["experiment_id"]))
        self.assertEqual(self.server.commands.get_nowait()[0], "stop")

    def test_invalid_requests_leave_queue_empty(self):
        # 잘못된 주행 요청은 제어기까지 전달되면 안 된다.
        # 반복 횟수 초과, 음수 전진 거리, 잘못된 자료형과 깨진 JSON을 보낸다. 모두 400이고 대기열은 비어 있어야 한다.
        for body in ('{"repetitions":101}', '{"scenario":"forward","distance":-1}', "null", "{"):
            self.assertEqual(self.request("POST", "/commands/run", body)[0], 400)
        self.assertTrue(self.server.commands.empty())

    def test_wait_for_pose(self):
        # 첫 위치를 모르는 상태에서 자동 주행을 시작하면 안 된다.
        # 자세 수신 대기 상태로 설정하고 실행을 요청한다. 503 응답과 빈 대기열을 확인한다.
        self.server.update_snapshot({"status": "waiting"})
        self.assertEqual(self.request("POST", "/commands/run")[0], 503)
        self.assertTrue(self.server.commands.empty())

    def test_preview_never_starts_robot_and_blocked_goal_is_rejected(self):
        # 경로 미리보기는 이동 명령을 만들지 않으며 실행과 같은 장애물 기준을 적용한다.
        # 우회 경로가 만들어지는지 본 뒤 테이블 내부를 목표로 지정한다. 미리보기·실행 모두 거절돼야 한다.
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
        # 수동 초기화에는 유효한 매장 정보만 전달한다.
        # 8 × 6 m 매장으로 초기화해 대기열의 너비를 확인한다. 크기를 생략하면 400이어야 한다.
        self.assertEqual(
            self.request("POST", "/commands/reset", '{"width":8,"height":6,"tables":[]}')[0], 202
        )
        self.assertEqual(self.server.commands.get_nowait()[2]["width"], 8)
        self.assertEqual(self.request("POST", "/commands/reset", '{"tables":[]}')[0], 400)

    def test_random_preview_returns_candidates_without_committing_target(self):
        # 랜덤 주행의 미리보기 단계에서 특정 테이블을 미리 확정하지 않는다.
        # 기본 매장의 후보 6개를 조회하고 대기열이 비었는지 본다. 실행 요청에는 고정 좌표 없이 같은 수의 후보가 실려야 한다.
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
        # 실행 요청 접수 직후 이전 상태가 늦게 도착해도 다음 실험이 끼어들면 안 된다.
        # 수동·초기화·중단 상태를 순서대로 전달한다. 진행 중에는 추가 요청을 막고 중단된 뒤 다시 접수하는지 본다.
        self.assertEqual(self.request("POST", "/commands/run")[0], 202)
        self.server.update_snapshot({"status": "manual"})
        self.assertEqual(self.request("POST", "/commands/run")[0], 409)
        self.assertEqual(self.request("POST", "/commands/stop")[0], 202)
        self.server.update_snapshot({"status": "resetting"})
        self.assertEqual(self.request("POST", "/commands/reset")[0], 409)
        self.server.update_snapshot({"status": "stopped"})
        self.assertEqual(self.request("POST", "/commands/run")[0], 202)
