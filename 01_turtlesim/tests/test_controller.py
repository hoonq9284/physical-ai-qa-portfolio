"""실제 제어기의 명령 처리와 상태 전이를 검사한다. ROS 2 통신만 대역으로 교체한다."""

import sys
import unittest
from pathlib import Path
from queue import SimpleQueue
from types import SimpleNamespace
from unittest.mock import Mock, patch

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "automation"))
sys.path.insert(0, str(ROOT / "services" / "controller"))

# import할 때만 대역을 써서 다른 테스트의 ROS 2 패키지에 영향을 주지 않는다.
with patch.dict(
    sys.modules,
    {
        "rclpy": Mock(),
        "rclpy.node": SimpleNamespace(Node=object),
        "geometry_msgs.msg": SimpleNamespace(Twist=Mock),
        "std_srvs.srv": SimpleNamespace(Empty=Mock),
        "turtlesim.msg": SimpleNamespace(Pose=object),
    },
):
    from controller import MotionController


class ControllerTests(unittest.TestCase):
    def setUp(self):
        # 노드 생성과 타이머 등록 없이 2회차가 진행 중인 상황을 구성한다.
        robot = self.robot = object.__new__(MotionController)
        robot.server = SimpleNamespace(
            commands=SimpleQueue(), runs=({"iteration": 1},), update_snapshot=Mock()
        )
        robot.velocity_publisher = Mock()
        robot.velocity_publisher.get_subscription_count.return_value = 1
        robot.reset_service = Mock()
        robot.reset_service.service_is_ready.return_value = True
        robot.interruption = robot.guard = robot.layout = robot.crossing = robot.reset_request = None
        robot.status = "automatic"
        robot.plan = {}
        robot.drive_log = Mock(iteration=2, raw_log="test")
        robot.start_pose = robot.latest_pose = object()
        robot.started_at = "2026-12-27T00:00:00+00:00"
        robot.start_seconds = 10
        robot.last_received_seconds = 11
        robot.reset_deadline = 12
        robot.samples = []
        robot.results = [{"verdict": "PASS"}]
        robot.summary = {"pass_rate": 1}
        robot.parameters = {"scenario": "delivery"}
        robot.experiment_id = "test"

    def tick(self, now):
        with patch("time.monotonic", return_value=now):
            self.robot.update()

    def stop(self):
        self.robot.handle_command(("stop", 11, None, None, []), 11)

    def test_manual_reconnect_keeps_store_origin_and_wall_guard(self):
        # 수동 주행 중 위치 수신이 끊겨도 매장 원점과 벽의 위치가 바뀌면 안 된다.
        # 2.26 m 전진한 상태에서 수신을 끊고 이동을 요청한다. 복구 후 좌표를 대조하고 벽 앞에서 전진이 차단되는지 본다.
        robot = self.robot
        robot.parameters = robot.experiment_id = robot.drive_log = None
        robot.layout = {"width": 10, "height": 8, "tables": []}
        robot.status = "manual"
        robot.start_pose = SimpleNamespace(x=5.5, y=5.5)
        robot.latest_pose = SimpleNamespace(
            x=7.76, y=5.5, theta=0, linear_velocity=0, angular_velocity=0
        )
        self.tick(12)
        self.assertEqual(robot.status, "waiting")
        robot.handle_command(("forward", 12, None, None, []), 12)
        self.assertEqual(robot.forward_speed, 0)
        robot.last_received_seconds = 12.1
        self.tick(12.1)
        self.assertEqual(robot.status, "manual")
        self.assertAlmostEqual(robot.position()[0], 2.26)
        self.assertAlmostEqual(robot.samples[-1]["horizontal_position"], 2.26)
        robot.latest_pose.x = 10.25
        robot.handle_command(("forward", 12.11, None, None, []), 12.11)
        self.assertEqual(robot.guard, "wall")
        self.assertEqual(robot.forward_speed, 0)

    def test_completed_run_survives_pose_loss_without_new_experiment(self):
        # 주행을 마친 뒤 통신이 끊겨도 사용자가 확인하던 결과를 유지해야 한다.
        # 마지막 수신 후 500 ms와 510 ms를 비교한다. 복구 시 연결 표시만 바뀌고 실험 번호·표본·판정은 같아야 한다.
        robot = self.robot
        robot.status = "completed"
        robot.completed_pose_available = True
        record = {
            "status": "completed",
            "experiment_id": "test",
            "report": robot.results[0],
            "samples": [{"elapsed_seconds": 1}],
        }
        robot.server.runs = (record,)
        self.tick(11.5)
        robot.server.update_snapshot.assert_not_called()
        self.tick(11.51)
        offline = robot.server.update_snapshot.call_args.args[0]
        self.assertFalse(offline["pose_available"])
        self.assertEqual(offline["status"], "completed")
        self.tick(12)
        robot.server.update_snapshot.assert_called_once()
        robot.last_received_seconds = 12.05
        self.tick(12.06)
        recovered = robot.server.update_snapshot.call_args.args[0]
        self.assertEqual(recovered, {**offline, "pose_available": True})
        self.assertEqual(recovered["experiment_id"], "test")
        self.assertEqual(recovered["parameters"], {"scenario": "delivery"})
        self.assertEqual(recovered["report"], record["report"])
        self.assertEqual(recovered["samples"], record["samples"])
        self.assertEqual(robot.server.runs, (record,))

    def test_stop_twice_keeps_results_and_logs_one_cancellation(self):
        # 정지를 두 번 눌러도 이미 끝난 회차가 사라지거나 중단 로그가 두 번 남으면 안 된다.
        # 2회차에 정지 명령을 연속으로 보낸다. 1회차 결과와 실험 번호, 중단 이벤트 한 건, 두 속도 0을 확인한다.
        self.stop()
        self.stop()
        self.assertEqual(self.robot.status, "stopped")
        self.assertEqual(self.robot.experiment_id, "test")
        self.assertEqual(len(self.robot.results), 1)
        self.robot.drive_log.emit.assert_called_once_with(1, "run_cancelled")
        self.assertEqual(self.robot.forward_speed, 0)
        self.assertEqual(self.robot.rotation_speed, 0)

    def test_stop_arriving_after_completion_does_not_switch_to_manual(self):
        # 완료 처리 직후 도착한 정지 명령이 수동 주행을 시작하는지 검사한다.
        # 완료 상태에서 정지를 보낸다. 상태와 실험 번호, 결과 수를 유지하고 속도 명령은 한 번 발행해야 한다.
        self.robot.status = "completed"
        self.stop()
        self.assertEqual(self.robot.status, "completed")
        self.assertEqual(self.robot.experiment_id, "test")
        self.assertEqual(len(self.robot.results), 1)
        self.robot.velocity_publisher.publish.assert_called_once()

    def test_reset_timeout_survives_missing_pose_then_recovery(self):
        # 초기화 시간 초과 원인이 다음 제어 주기나 재연결 과정에서 사라지면 안 된다.
        # 응답을 보류한 채 제한 시간을 넘긴다. 연결을 끊었다가 복구한 뒤에도 같은 실험의 중단 사유가 표시돼야 한다.
        robot = self.robot
        robot.status = "resetting"
        robot.start_pose = None
        robot.reset_request = Mock()
        robot.reset_request.done.return_value = False
        self.tick(12.1)
        self.tick(12.12)
        snapshot = robot.server.update_snapshot.call_args.args[0]
        self.assertEqual(snapshot["status"], "stopped")
        self.assertIn("초과", snapshot["error"])
        robot.velocity_publisher.get_subscription_count.return_value = 0
        self.tick(13)
        self.assertEqual(robot.status, "waiting")
        robot.velocity_publisher.get_subscription_count.return_value = 1
        robot.latest_pose = object()
        robot.last_received_seconds = 13.01
        self.tick(13.02)
        self.assertEqual(robot.status, "stopped")
        self.assertEqual(robot.server.update_snapshot.call_args.args[0]["error"], snapshot["error"])
        self.assertEqual(robot.experiment_id, "test")

    def test_stop_during_reset_is_not_replaced_by_timeout(self):
        # 초기화 중 사용자가 취소한 실험은 나중에 시간 초과로 바뀌면 안 된다.
        # 초기화 응답을 기다리다가 정지한 뒤 제한 시간을 넘긴다. 취소 로그 한 건만 남고 오류가 없어야 한다.
        robot = self.robot
        robot.status = "resetting"
        robot.start_pose = None
        robot.reset_request = Mock()
        robot.reset_request.done.return_value = False
        self.stop()
        self.tick(12.02)
        self.tick(12.04)
        self.assertEqual(robot.status, "stopped")
        self.assertEqual(robot.experiment_id, "test")
        robot.drive_log.emit.assert_called_once_with(0, "run_cancelled")
        self.assertNotIn("error", robot.server.update_snapshot.call_args.args[0])
