"""저장 기록과 경계값을 이용하는 회귀 시험. 실행 중인 로봇을 초기화하지 않는다."""

import json
import math
import random
import sys
import unittest
from contextlib import redirect_stderr, redirect_stdout
from copy import deepcopy
from io import StringIO
from pathlib import Path
from unittest.mock import patch

# 저장소 안의 판정 함수와 명령 정책만 가져온다. 실제 제어 노드를 실행하지 않아도 된다.
ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "automation"))
sys.path.insert(0, str(ROOT / "services" / "controller"))
from check import capture_runs, main, print_results, reports_agree, verify_recordings
from crossing import choose_crossing, pedestrian_at, stop_signal_due
from evaluation import (
    Checkpoint,
    evaluate_checkpoint,
    evaluate_run,
    evaluate_speeds,
    expected_checkpoints,
    observation_gap,
    summarize,
    verdict,
)
from motion import command_velocity, motion_schedule, planned_command
from scenarios import parameters_for


# 시험마다 파일을 새로 읽는다. 일부러 표본을 지우거나 뒤집어도 원본 파일과 다음 시험에는 영향이 없다.
def read_recording(relative_path):
    return json.loads((ROOT / relative_path).read_text(encoding="utf-8"))


def sample(seconds, horizontal=0, vertical=0, heading=0):
    return {
        "elapsed_seconds": seconds,
        "horizontal_position": horizontal,
        "vertical_position": vertical,
        "heading_degrees": heading,
        "commanded_forward_speed": 0,
        "commanded_radians_per_second": 0,
    }


def reference_run():
    # 손으로 정한 이상적인 경로다. 화면의 대표 기록이 바뀌어도 기대 좌표는 유지된다.
    return {
        "status": "completed",
        "samples": [sample(0), sample(3, 3), sample(4, 3, 0, 90), sample(6.5, 3, 2, 90)],
    }


class MotionTests(unittest.TestCase):
    def test_command_transitions(self):
        # 전환 직전과 경계 시각을 비교한다. 3초에도 전진하면 방향 전환 시점이 한 단계 늦어진다.
        for elapsed, expected in [
            (0, "forward"),
            (2.99, "forward"),
            (3, "turn-left"),
            (4, "forward"),
            (6, "stop"),
            (6.5, "stop"),
        ]:
            with self.subTest(elapsed=elapsed):
                self.assertEqual(planned_command(elapsed, motion_schedule(parameters_for({}))), expected)

    def test_recorded_pass_and_failure(self):
        # 정상 기록은 세 번 모두 통과해야 한다. 회전 오차 사례는 회전과 도착의 실패를 모두 검출해야 시험이 통과한다.
        for recording, expected in [
            (reference_run(), ["PASS", "PASS", "PASS"]),
            (read_recording("automation/fixtures/turn-deviation.json"), ["PASS", "FAIL", "FAIL"]),
        ]:
            report = evaluate_run(recording)
            if "report" in recording:
                self.assertTrue(reports_agree(recording["report"], report))
            self.assertEqual([point["verdict"] for point in report["checkpoints"]], expected)

    def test_threshold_and_angle_wrap(self):
        # 359°에서 2°까지의 작은 차이는 3°다. 위치와 방향을 모두 허용 경계에 놓고 포함 여부를 확인한다.
        target = Checkpoint("테스트", 0, 0, 0, 359)
        sample = {
            "elapsed_seconds": 0,
            "horizontal_position": 0.15,
            "vertical_position": 0,
            "heading_degrees": 2,
        }
        result = evaluate_checkpoint(target, [sample])
        self.assertEqual(result["heading_error_degrees"], 3)
        self.assertEqual(result["verdict"], "PASS")
        # 축별로는 허용 범위 안에 있어도 대각선 거리는 초과한다.
        sample["vertical_position"] = 0.01
        self.assertEqual(evaluate_checkpoint(target, [sample])["verdict"], "FAIL")

    def test_missing_observations_do_not_pass(self):
        recording = reference_run()
        # 4초 앞뒤의 표본을 일부러 제거한다. 가까운 관측이 없으면 임의로 통과·실패를 결정하지 않아야 한다.
        recording["samples"] = [
            sample for sample in recording["samples"] if abs(sample["elapsed_seconds"] - 4) > 0.1
        ]
        self.assertEqual(evaluate_run(recording)["checkpoints"][1]["verdict"], "INCOMPLETE")

    def test_clock_reversal_and_missing_data(self):
        recording = reference_run()
        # 기록 자체가 잘못된 두 경우를 검증한다. 역순 시각과 빈 기록 모두 계산 전에 거절해야 한다.
        recording["samples"].reverse()
        with self.assertRaises(ValueError):
            evaluate_run(recording)
        recording["samples"] = []
        with self.assertRaises(ValueError):
            evaluate_run(recording)

    def test_display_consistency(self):
        # 실제 환경 간에 관측한 소수점 끝자리 차이는 허용하되 판정이 뒤집힌 경우는 거절한다.
        self.assertTrue(reports_agree(0.18528948261716857, 0.1852894826171686))
        self.assertFalse(reports_agree({"verdict": "PASS"}, {"verdict": "FAIL"}))
        self.assertFalse(reports_agree({"collision": 0}, {"collision": False}))

    def test_tool_errors_are_distinct_from_incomplete_runs(self):
        for arguments in (["--unknown"], ["--recording", "missing.json"], ["--live"]):
            with (
                self.subTest(arguments=arguments),
                patch.object(sys, "argv", ["check.py", *arguments]),
                patch("check.fetch", side_effect=ConnectionError("연결 실패")),
                redirect_stderr(StringIO()),
                self.assertRaises(SystemExit) as error,
            ):
                main()
            self.assertEqual(error.exception.code, 3)

    def test_save_protects_example_on_failure_or_missing_data(self):
        failed = read_recording("automation/fixtures/turn-deviation.json")
        for recording, expected in [(failed, 1), (reference_run(), 2)]:
            recording["report"] = evaluate_run(recording)
            with (
                patch.object(sys, "argv", ["check.py", "--live", "--save"]),
                patch("check.capture_runs", return_value=[recording]),
                patch("check.RECORDING_PATH") as destination,
                redirect_stdout(StringIO()),
                redirect_stderr(StringIO()),
            ):
                self.assertEqual(main(), expected)
                destination.write_text.assert_not_called()

    def test_save_requests_utf8_without_replacing_the_fixture(self):
        recording = read_recording("automation/fixtures/run.json")
        with (
            patch.object(sys, "argv", ["check.py", "--live", "--save"]),
            patch("check.capture_runs", return_value=[recording]),
            patch("check.RECORDING_PATH") as destination,
            redirect_stdout(StringIO()),
        ):
            self.assertEqual(main(), 0)
        saved = destination.write_text.call_args
        self.assertEqual(saved.kwargs["encoding"], "utf-8")
        self.assertIn("서빙", saved.args[0])
        self.assertEqual(json.loads(saved.args[0]), recording)

    def test_batch_failure_exit_code_precedes_missing_data(self):
        failure = evaluate_run(read_recording("automation/fixtures/turn-deviation.json"))
        incomplete = evaluate_run(reference_run())
        with redirect_stdout(StringIO()):
            self.assertEqual(print_results([incomplete]), 2)
            self.assertEqual(print_results([failure, incomplete]), 1)


class RouteAndStopTests(unittest.TestCase):
    def test_route_turns_toward_target(self):
        for vertical, turn, heading in [(3, "turn-left", 90), (-3, "turn-right", -90)]:
            parameters = parameters_for({"distance": 2, "target_y": vertical, "linear_speed": 2})
            self.assertEqual(motion_schedule(parameters)[1], (2, turn))
            self.assertEqual(
                expected_checkpoints(parameters)[-1], Checkpoint("도착", 4, 2, vertical, heading)
            )
        straight = parameters_for({"target_y": 0})
        self.assertEqual(motion_schedule(straight), [(3, "forward"), (3.5, "stop")])
        self.assertEqual(expected_checkpoints(straight)[-1], Checkpoint("정지", 3.5, 3, 0, 0))

    def test_arc_moves_and_turns_at_once(self):
        parameters = parameters_for({"scenario": "arc", "linear_speed": 1, "angular_speed": 45})
        self.assertEqual(motion_schedule(parameters), [(2, "arc"), (2.5, "stop")])
        speed, rotation = command_velocity("arc", parameters)
        # ROS 2의 속도 메시지는 정수 1도 실수 1.0으로 변환해 보내야 한다.
        self.assertIsInstance(speed, float)
        self.assertEqual((speed, rotation), (1.0, math.pi / 4))
        middle, end, stopped = expected_checkpoints(parameters)
        self.assertAlmostEqual(end.horizontal_position, 4 / math.pi)
        self.assertAlmostEqual(stopped.vertical_position, 4 / math.pi)
        self.assertEqual(middle.heading_degrees, 45)
        # 같은 도착점으로 대각선 이동한 경우에는 중간 지점에서 실패해야 한다.
        diagonal = sample(1, 2 / math.pi, 2 / math.pi, 45)
        self.assertEqual(evaluate_checkpoint(middle, [diagonal])["verdict"], "FAIL")

    def test_only_supported_inputs(self):
        for request in (
            {"target_y": -4.01},
            {"target_y": 4.01},
            {"obstacle": 1},
            {"scenario": "arc", "arc_angle": 0},
            {"scenario": "arc", "arc_angle": 180, "angular_speed": 30, "linear_speed": 2},
            {"scenario": "route", "distance": 0, "target_y": 0},
            {"scenario": "left", "target_y": 1},
        ):
            with self.subTest(request=request), self.assertRaises((ValueError, TypeError)):
                parameters_for(request)

    def test_negative_and_zero_horizontal_targets(self):
        route = parameters_for({"distance": -2, "target_y": -1})
        self.assertEqual(motion_schedule(route)[0], (2, "backward"))
        self.assertEqual(expected_checkpoints(route)[-1], Checkpoint("도착", 4.5, -2, -1, -90))
        vertical = parameters_for({"distance": 0, "target_y": 1})
        self.assertEqual(motion_schedule(vertical)[0], (1, "turn-left"))
        self.assertEqual(len(expected_checkpoints(vertical)), 2)

    def test_arc_can_turn_right(self):
        parameters = parameters_for({"scenario": "arc", "arc_angle": -90})
        self.assertLess(command_velocity("arc", parameters)[1], 0)
        self.assertAlmostEqual(expected_checkpoints(parameters)[-1].vertical_position, -2 / math.pi)

    def test_crossing_varies_across_both_legs(self):
        generator = random.Random(24)
        route = parameters_for({"distance": -2, "target_y": 3, "obstacle": True})
        plans = [choose_crossing(route, generator) for _ in range(25)]
        self.assertTrue(any(plan["center_y"] > 0 for plan in plans))
        self.assertTrue(any(plan["center_y"] == 0 for plan in plans))
        self.assertGreater(len({(plan["center_x"], plan["center_y"]) for plan in plans}), 20)
        for plan in plans:
            entry = plan["entry_seconds"]
            self.assertFalse(pedestrian_at(plan, entry - 0.01)["blocking"])
            center = pedestrian_at(plan, entry + plan["duration_seconds"] / 2)
            self.assertTrue(center["blocking"])
            self.assertAlmostEqual(center["x"], plan["center_x"])
            self.assertAlmostEqual(center["y"], plan["center_y"])
            self.assertFalse(pedestrian_at(plan, entry + plan["duration_seconds"] + 0.01)["blocking"])

    def obstacle_run(self, direction=1, delay=0.05):
        # 독립적으로 만든 좌표와 속도 표본. 1초에 횡단 구간에 진입하고 2.2초에 벗어난다.
        observations = []
        crossing = {
            "center_x": 2.5 * direction,
            "center_y": 0,
            "normal_x": 0,
            "normal_y": 1,
            "entry_seconds": 1,
            "duration_seconds": 1.2,
        }
        for index in range(95):
            seconds = index / 20
            motion = seconds if seconds < 1 else max(1, seconds - 1.2)
            item = sample(seconds, direction * min(motion, 3))
            moving = seconds < 1 + delay or 2.2 <= seconds < 4.2
            item.update(
                measured_linear_speed=1.0 if moving else 0.0,
                measured_angular_speed=0.0,
                commanded_forward_speed=direction if seconds < 1 or 2.2 <= seconds < 4.2 else 0,
                pedestrian={"x": direction * 2.5, "y": (index - 32) * 0.0375 + 1e-9},
            )
            observations.append(item)
        return {
            "status": "completed",
            "samples": observations,
            "crossing": crossing,
            "parameters": {
                "scenario": "forward" if direction == 1 else "backward",
                "distance": 3,
                "obstacle": True,
            },
        }

    def test_response_uses_measured_speed_and_resumes(self):
        for direction in (1, -1):
            report = evaluate_run(self.obstacle_run(direction, 0.2))
            self.assertEqual(verdict(report), "PASS")
            self.assertAlmostEqual(report["stopping"]["response_seconds"], 0.2)
            self.assertAlmostEqual(report["checkpoints"][-1]["sample_seconds"], 4.7)
        self.assertEqual(evaluate_run(self.obstacle_run(delay=0.25))["stopping"]["reason"], "정지 지연")
        self.assertEqual(verdict(evaluate_run(self.obstacle_run(delay=2))), "FAIL")

    def test_clearance_includes_intermediate_positions(self):
        for gap, expected in [(0.301, "PASS"), (0.30, "FAIL")]:
            record = self.obstacle_run()
            record["samples"][32]["pedestrian"]["x"] = 1 + gap
            self.assertEqual(verdict(evaluate_run(record)), expected)

    def test_observed_collision_takes_priority_over_missing_coordinates(self):
        record = self.obstacle_run()
        del record["samples"][21]["pedestrian"]["x"]
        self.assertEqual(verdict(evaluate_run(record)), "INCOMPLETE")
        record["samples"][32]["pedestrian"]["x"] = 1.2
        report = evaluate_run(record)
        self.assertTrue(report["stopping"]["collision"])
        self.assertEqual(verdict(report), "FAIL")

    def test_stop_distance_boundary(self):
        for distance, expected in [(1.5, "PASS"), (1.49999, "FAIL")]:
            record = self.obstacle_run()
            record["crossing"]["center_x"] = 1 + distance
            for item in record["samples"]:
                item["pedestrian"]["x"] = 1 + distance
            result = evaluate_run(record)
            self.assertAlmostEqual(result["stopping"]["stop_distance"], distance)
            self.assertEqual(verdict(result), expected)

    def test_stop_signal_boundary_and_validation(self):
        self.assertEqual(parameters_for({"obstacle": True})["stop_signal_delay_milliseconds"], 0)
        self.assertTrue(stop_signal_due(1, 1, 0))
        self.assertFalse(stop_signal_due(1, 1.199, 200))
        self.assertTrue(stop_signal_due(1, 1.200, 200))
        for value in [-1, 4001, True, None]:
            with self.assertRaises(ValueError):
                parameters_for({"obstacle": True, "stop_signal_delay_milliseconds": value})
        with self.assertRaises(ValueError):
            parameters_for({"obstacle": False, "stop_signal_delay_milliseconds": 100})

    def test_delay_setting_alone_does_not_decide_collision(self):
        # 검사기는 설정을 정답으로 쓰지 않는다. 실제 진입 후 관측한 좌표와 정지로 판정한다.
        record = self.obstacle_run()
        record["parameters"]["stop_signal_delay_milliseconds"] = 1000
        stop = evaluate_run(record)["stopping"]
        self.assertFalse(stop["collision"])
        self.assertAlmostEqual(stop["response_seconds"], 0.05)

    def test_collision_is_measured_even_at_zero_delay(self):
        record = self.obstacle_run()
        record["samples"][32]["pedestrian"]["x"] = 1.25
        report = evaluate_run(record)
        self.assertTrue(report["stopping"]["collision"])
        self.assertEqual(verdict(report), "FAIL")

    def test_speed_uses_feedback_even_if_endpoint_is_correct(self):
        record = self.obstacle_run()
        record["samples"][10]["measured_linear_speed"] = 0.8
        report = evaluate_run(record)
        self.assertTrue(all(point["verdict"] == "PASS" for point in report["checkpoints"]))
        self.assertEqual(report["speeds"]["linear_speed"]["verdict"], "FAIL")
        self.assertEqual(verdict(report), "FAIL")

    def test_angular_speed_each_observation_and_direction(self):
        parameters = parameters_for({"scenario": "left", "angular_speed": 90})
        for values, outcome in [
            ([90, 90], "PASS"),
            ([88.2, 91.8], "PASS"),
            ([80, 100], "FAIL"),
            ([-90, -90], "FAIL"),
            ([None, 90], "INCOMPLETE"),
        ]:
            samples = []
            for index, value in enumerate([0, *values]):
                item = sample(index / 10)
                item.update(
                    commanded_radians_per_second=math.pi / 2,
                    measured_angular_speed=math.radians(value) if value is not None else None,
                )
                samples.append(item)
            result = evaluate_speeds(parameters, samples)["angular_speed"]
            self.assertEqual(result["verdict"], outcome)
            if values == [80, 100]:
                self.assertAlmostEqual(result["measured_mean"], 90)

    def test_delivery_incorrect_constant_command(self):
        parameters = parameters_for({"scenario": "delivery", "angular_speed": 90})
        samples = [
            dict(
                sample(index / 10),
                commanded_radians_per_second=math.radians(80),
                measured_angular_speed=math.radians(80),
            )
            for index in range(3)
        ]
        self.assertEqual(evaluate_speeds(parameters, samples)["angular_speed"]["verdict"], "FAIL")

    def test_delivery_ramp_uses_limits_without_claiming_constant_speed(self):
        parameters = parameters_for({"scenario": "delivery", "linear_speed": 1, "angular_speed": 90})
        samples = [
            dict(
                sample(index * 0.02),
                commanded_forward_speed=speed,
                measured_linear_speed=speed,
                commanded_radians_per_second=speed,
                measured_angular_speed=speed,
            )
            for index, speed in enumerate((0.4, 0.3, 0.2, 0.1, 0))
        ]
        for axis in evaluate_speeds(parameters, samples).values():
            self.assertEqual(axis["verdict"], "PASS")
            self.assertEqual(axis["stable_samples"], 0)
            self.assertIsNone(axis["measured_mean"])
        for field, value, expected in [
            ("measured_linear_speed", None, "INCOMPLETE"),
            ("pose_age_seconds", 0.1, "INCOMPLETE"),
            ("measured_linear_speed", 1.03, "FAIL"),
            ("commanded_forward_speed", 1.03, "FAIL"),
        ]:
            changed = deepcopy(samples)
            changed[1][field] = value
            self.assertEqual(evaluate_speeds(parameters, changed)["linear_speed"]["verdict"], expected)

    def test_speed_needs_stable_feedback(self):
        parameters = parameters_for({"scenario": "forward"})
        observations = [
            dict(sample(index / 100), commanded_forward_speed=1, measured_linear_speed=1)
            for index in range(8)
        ]
        self.assertEqual(
            evaluate_speeds(parameters, observations)["linear_speed"]["verdict"], "INCOMPLETE"
        )

    def test_moving_before_clear_or_failing_to_resume(self):
        record = self.obstacle_run()
        record["samples"][30]["measured_linear_speed"] = 0.1
        self.assertEqual(verdict(evaluate_run(record)), "FAIL")
        record = self.obstacle_run()
        for item in record["samples"][44:]:
            item["measured_linear_speed"] = 0
        self.assertEqual(verdict(evaluate_run(record)), "FAIL")

    def test_observation_gap_distinguishes_scheduler_and_pose(self):
        self.assertIsNone(observation_gap(1, dict(sample(1.08), pose_age_seconds=0.08)))
        for interval, age, cause in [
            (0.081, 0, "sampling_delay"),
            (0.02, 0.081, "stale_pose"),
            (0.1, 0.09, "both"),
        ]:
            gap = observation_gap(1, dict(sample(1 + interval), pose_age_seconds=age))
            self.assertEqual(gap["cause"], cause)
            self.assertAlmostEqual(gap["sample_interval_seconds"], interval)
            self.assertAlmostEqual(gap["pose_age_seconds"], age)

    def test_late_gap_preserves_completed_stop_but_blocks_run(self):
        record = self.obstacle_run()
        record["parameters"]["layout"] = {"width": 10, "height": 10, "tables": []}
        for item in record["samples"][55:]:
            item["pedestrian"]["visible"] = False
        record["samples"][70]["pose_age_seconds"] = 0.091
        result = evaluate_run(record)
        self.assertEqual(result["stopping"]["verdict"], "PASS")
        self.assertEqual(result["safety"]["verdict"], "INCOMPLETE")
        self.assertEqual(result["observation_gap"]["cause"], "stale_pose")
        self.assertEqual(verdict(result), "INCOMPLETE")
        record["samples"][32]["pedestrian"]["x"] = 1.25
        self.assertEqual(verdict(evaluate_run(record)), "FAIL")

    def test_stale_pose_while_driving_does_not_void_an_earlier_turn(self):
        parameters = parameters_for({"scenario": "delivery", "angular_speed": 90, "linear_speed": 1})
        observations = []
        for index in range(25):
            turning = index < 10
            item = sample(index * 0.02)
            item.update(
                commanded_forward_speed=0 if turning or index == 22 else 1,
                measured_linear_speed=0 if turning else 1,
                commanded_radians_per_second=math.pi / 2 if turning else 0,
                measured_angular_speed=math.pi / 2 if turning else 0,
                pose_age_seconds=0.1 if index == 22 else 0,
            )
            observations.append(item)
        results = evaluate_speeds(parameters, observations)
        self.assertEqual(results["linear_speed"]["verdict"], "INCOMPLETE")
        self.assertEqual(results["angular_speed"]["verdict"], "PASS")

    def test_stop_requires_uninterrupted_observation(self):
        recording = self.obstacle_run()
        del recording["samples"][23]
        self.assertEqual(verdict(evaluate_run(recording)), "INCOMPLETE")
        for name in ("measured_linear_speed", "pedestrian"):
            recording = self.obstacle_run()
            del recording["samples"][22][name]
            self.assertEqual(verdict(evaluate_run(recording)), "INCOMPLETE")


class ScenarioTests(unittest.TestCase):
    def test_six_scenarios(self):
        # 실제 명령을 생성하는 함수와 별개로 각 동작의 도착 위치와 종료 시각을 명시한다.
        targets = {
            "forward": (3.5, 3, 0, 0),
            "backward": (3.5, -3, 0, 0),
            "left": (1.5, 0, 0, 90),
            "right": (1.5, 0, 0, -90),
            "stop": (1, 0, 0, 0),
            "route": (6.5, 3, 2, 90),
        }
        for name, expected in targets.items():
            with self.subTest(scenario=name):
                parameters = parameters_for({"scenario": name})
                target = expected_checkpoints(parameters)[-1]
                self.assertEqual(
                    (
                        target.elapsed_seconds,
                        target.horizontal_position,
                        target.vertical_position,
                        target.heading_degrees,
                    ),
                    expected,
                )
                self.assertEqual(motion_schedule(parameters)[-1], (expected[0], "stop"))

    def test_speed_sign_and_angle_conversion(self):
        self.assertEqual(command_velocity("backward", {"linear_speed": 2}), (-2, 0))
        self.assertAlmostEqual(command_velocity("turn-right", {"angular_speed": 60})[1], -math.pi / 3)
        self.assertEqual(command_velocity("turn-left"), (0, math.pi / 2))
        self.assertEqual(command_velocity("stop"), (0, 0))

    def test_custom_timing(self):
        parameters = parameters_for({"distance": 1, "linear_speed": 2, "angular_speed": 45})
        self.assertEqual(
            motion_schedule(parameters),
            [(0.5, "forward"), (2.5, "turn-left"), (3.5, "forward"), (4, "stop")],
        )
        self.assertEqual(expected_checkpoints(parameters)[-1], Checkpoint("도착", 4, 1, 2, 90))

    def test_lower_and_upper_limits(self):
        for settings in [
            {"distance": 0.5, "linear_speed": 2, "angular_speed": 120, "repetitions": 1},
            {"distance": 4, "linear_speed": 0.5, "angular_speed": 30, "repetitions": 100},
        ]:
            self.assertEqual(
                parameters_for(settings),
                {"scenario": "route", "target_y": 2, "obstacle": False, **settings},
            )

    def test_invalid_input(self):
        for settings in [
            None,
            [],
            {"scenario": "fly"},
            {"scenario": "stop", "distance": 1},
            {"distance": 4.01},
            {"linear_speed": 0},
            {"angle": 180, "scenario": "route"},
            {"scenario": "left", "angle": 181},
            {"angular_speed": math.nan},
            {"repetitions": True},
            {"repetitions": 1.5},
            {"repetitions": 101},
        ]:
            with self.subTest(settings=settings), self.assertRaises((TypeError, ValueError)):
                parameters_for(settings)

    def test_stationary_must_not_leave_and_return(self):
        samples = [
            dict(sample(index / 20), measured_linear_speed=0, measured_angular_speed=0)
            for index in range(21)
        ]
        record = {"status": "completed", "parameters": {"scenario": "stop"}, "samples": samples}
        self.assertEqual(verdict(evaluate_run(record)), "PASS")
        samples[10]["horizontal_position"] = 0.16
        self.assertEqual(verdict(evaluate_run(record)), "FAIL")
        del samples[10]
        self.assertEqual(verdict(evaluate_run(record)), "INCOMPLETE")

    def test_stationary_feedback_and_gap_precedence(self):
        samples = [
            dict(sample(i / 20), measured_linear_speed=0, measured_angular_speed=0) for i in range(21)
        ]
        record = {"status": "completed", "parameters": {"scenario": "stop"}, "samples": samples}
        samples[8]["measured_angular_speed"] = 0.01
        self.assertEqual(verdict(evaluate_run(record)), "FAIL")
        samples[8]["measured_angular_speed"] = None
        self.assertEqual(verdict(evaluate_run(record)), "INCOMPLETE")
        samples[9]["measured_linear_speed"] = 0.01
        samples[12]["pose_age_seconds"] = 0.09
        self.assertEqual(verdict(evaluate_run(record)), "FAIL")

    def test_sample_time_boundary(self):
        point = Checkpoint("정지", 1, 0, 0, 0)
        for seconds, expected in [(1.079, "PASS"), (1.080, "PASS"), (1.081, "INCOMPLETE")]:
            self.assertEqual(evaluate_checkpoint(point, [sample(seconds)])["verdict"], expected)

    def test_pose_age_independent_of_sampling(self):
        record = reference_run()
        record["samples"][1]["pose_age_seconds"] = 0.081
        self.assertEqual(verdict(evaluate_run(record)), "INCOMPLETE")

    def test_rounding_never_changes_verdict(self):
        point = Checkpoint("경계", 0, 3, 0, 90)
        self.assertEqual(evaluate_checkpoint(point, [sample(0, 3.15, 0, 93)])["verdict"], "PASS")
        for observation in [sample(0, 3.15001, 0, 90), sample(0, 3, 0, 93.0001)]:
            self.assertEqual(evaluate_checkpoint(point, [observation])["verdict"], "FAIL")

    def test_invalid_measurement(self):
        for invalid in [True, None, float("inf"), float("nan")]:
            record = reference_run()
            record["samples"][1]["horizontal_position"] = invalid
            with self.assertRaises(ValueError):
                evaluate_run(record)

    def test_summary_excludes_unknown_errors_only(self):
        reports = [
            {"checkpoints": [{"verdict": outcome, "position_error": error, "heading_error_degrees": 0}]}
            for outcome, error in [("PASS", 0), ("FAIL", 0.2), ("INCOMPLETE", None)]
        ]
        result = summarize(reports)
        self.assertEqual(result["pass_rate"], 1 / 3)
        self.assertEqual(
            result["position_error"],
            {"mean": 0.1, "maximum": 0.2, "standard_deviation": 0.1, "percentile_95": 0.2},
        )
        self.assertIsNone(summarize(reports[-1:])["position_error"])

    @patch("check.time.sleep", return_value=None)
    def test_live_connection_loss_ends_request(self, _sleep):
        # 중단한 회차를 자동으로 재시도하거나 다른 실행 결과와 합치지 않는다.
        responses = [
            {"experiment_id": "A"},
            {"experiment_id": "A", "status": "waiting", "error": "ROS 2 연결 중단"},
        ]
        with (
            patch("check.fetch", side_effect=responses),
            self.assertRaisesRegex(RuntimeError, "ROS 2 연결 중단"),
        ):
            capture_runs(parameters_for({"scenario": "delivery"}))

    def test_batch_integrity(self):
        record = reference_run()
        record.update(parameters={"repetitions": 2}, iteration=1, experiment_id="A")
        record["report"] = evaluate_run(record)
        second = deepcopy(record)
        second["iteration"] = 2
        self.assertEqual(len(verify_recordings([record, second])), 2)
        for broken in [[record], [record, record], [record, dict(second, experiment_id="B")]]:
            with self.assertRaises(ValueError):
                verify_recordings(broken)
        second["samples"][1]["horizontal_position"] = 4
        with self.assertRaises(ValueError):
            verify_recordings([record, second])


if __name__ == "__main__":
    unittest.main()
