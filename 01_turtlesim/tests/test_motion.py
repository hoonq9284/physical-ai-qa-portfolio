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


def reference_run(heading=90):
    # 3 m 전진한 뒤 실제 회전 방향으로 2 m 더 이동한 위치를 계산한다.
    angle = math.radians(heading)
    arrival = sample(6.5, 3 + 2 * math.cos(angle), 2 * math.sin(angle), heading)
    return {
        "status": "completed",
        "samples": [sample(0), sample(3, 3), sample(4, 3, 0, heading), arrival],
    }


class MotionTests(unittest.TestCase):
    def test_command_transitions(self):
        # 복합 주행 명령이 각 구간의 종료 시각에 정확히 전환돼야 한다.
        # 3초 직전과 3·4·6·6.5초의 명령을 확인한다. 경계에 도달한 시점부터 다음 동작을 반환해야 한다.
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

    def test_turn_error_affects_arrival(self):
        # 회전이 부족하면 이후 직진 구간의 도착 위치도 달라진다.
        # 3 m 전진 뒤 90°와 85°로 각각 회전해 2 m 더 이동한다. 두 번째 경로에서는 회전과 도착 모두 실패해야 한다.
        for recording, expected in [
            (reference_run(), ["PASS", "PASS", "PASS"]),
            (reference_run(heading=85), ["PASS", "FAIL", "FAIL"]),
        ]:
            report = evaluate_run(recording)
            self.assertEqual([point["verdict"] for point in report["checkpoints"]], expected)

    def test_threshold_and_angle_wrap(self):
        # 방향은 원을 따라 가장 짧은 각도로, 위치는 두 축을 합친 직선거리로 평가한다.
        # 359°와 2°의 차이 3° 및 위치 오차 0.15 m는 통과한다. 세로 오차를 더해 거리 한계를 넘으면 실패해야 한다.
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
        # 검사 시점의 관측값이 없으면 멀리 떨어진 표본을 대신 써서 판정하면 안 된다.
        # 회전이 끝나는 4초 전후의 표본을 제거한다. 해당 검사 지점의 결과가 판정 보류인지 확인한다.
        recording = reference_run()
        recording["samples"] = [
            sample for sample in recording["samples"] if abs(sample["elapsed_seconds"] - 4) > 0.1
        ]
        self.assertEqual(evaluate_run(recording)["checkpoints"][1]["verdict"], "INCOMPLETE")

    def test_clock_reversal_and_missing_data(self):
        # 시간이 거꾸로 흐르거나 표본이 없는 기록은 평가할 수 없다.
        # 정상 경로의 표본 순서를 뒤집은 경우와 표본을 모두 비운 경우에 각각 예외가 발생해야 한다.
        recording = reference_run()
        recording["samples"].reverse()
        with self.assertRaises(ValueError):
            evaluate_run(recording)
        recording["samples"] = []
        with self.assertRaises(ValueError):
            evaluate_run(recording)

    def test_display_consistency(self):
        # 저장된 판정과 재계산한 결과를 비교할 때 부동소수점 끝자리 차이만 허용한다.
        # 아주 작은 수치 차이는 허용하되 PASS와 FAIL의 차이, 숫자 0과 논리값 False의 차이는 검출해야 한다.
        self.assertTrue(reports_agree(0.18528948261716857, 0.1852894826171686))
        self.assertFalse(reports_agree({"verdict": "PASS"}, {"verdict": "FAIL"}))
        self.assertFalse(reports_agree({"collision": 0}, {"collision": False}))

    def test_tool_errors_are_distinct_from_incomplete_runs(self):
        # 도구 실행 오류는 주행 결과의 판정 보류와 구분돼야 한다.
        # 알 수 없는 옵션, 없는 파일, 연결 실패를 차례로 재현한다. 모두 보류 코드 2와 다른 종료 코드 3이어야 한다.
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
        # 실패하거나 판정할 수 없는 주행이 기본 예시 파일을 덮어쓰면 안 된다.
        # 두 기록을 실시간 실행 결과로 대신 전달한다. 종료 코드 1·2를 각각 확인하고 파일 쓰기가 없었는지 검사한다.
        failed = reference_run(heading=85)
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
        # 통과한 주행의 한글과 측정값을 손실 없이 저장해야 한다.
        # 파일 쓰기를 가로채 UTF-8 지정과 한글 표시를 확인한다. 저장할 문자열을 다시 읽어 원본과 비교한다.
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
        # 한 묶음에 실패와 보류가 함께 있으면 실패를 우선한다.
        # 보류 기록만 전달하면 종료 코드 2, 회전 실패 기록을 함께 전달하면 1이 나와야 한다.
        failure = evaluate_run(reference_run(heading=85))
        incomplete = evaluate_run(reference_run())
        with redirect_stdout(StringIO()):
            self.assertEqual(print_results([incomplete]), 2)
            self.assertEqual(print_results([failure, incomplete]), 1)


class RouteAndStopTests(unittest.TestCase):
    def test_route_turns_toward_target(self):
        # 두 번째 목표의 Y 좌표가 복합 주행의 회전 방향을 결정한다.
        # 양수와 음수에서 좌우 회전, 도착 시각과 자세를 대조한다. 0이면 회전 구간이 없어야 한다.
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
        # 곡선 주행은 앞으로 이동하면서 동시에 회전해야 한다.
        # 1 m/s와 45°/s로 2초간 이동한 원호의 중간점과 종점을 계산한다. 종점이 같아도 대각선으로 이동하면 실패해야 한다.
        parameters = parameters_for({"scenario": "arc", "linear_speed": 1, "angular_speed": 45})
        self.assertEqual(motion_schedule(parameters), [(2, "arc"), (2.5, "stop")])
        speed, rotation = command_velocity("arc", parameters)
        # 입력값이 정수 1이어도 ROS 2 속도 메시지에는 실수 1.0을 전달해야 한다.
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
        # 주행 종류별로 사용할 수 있는 입력과 물리적으로 가능한 경로를 구분한다.
        # 범위를 벗어난 목표, 잘못된 장애물 값, 길이가 없거나 너무 큰 원호, 다른 동작의 옵션을 각각 거절하는지 본다.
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
        # 목표 X가 음수이면 후진하고 0이면 첫 직선 구간을 건너뛴다.
        # 음수와 0인 두 경로의 첫 명령을 비교한다. 각각 최종 자세와 남은 검사 지점 수도 확인한다.
        route = parameters_for({"distance": -2, "target_y": -1})
        self.assertEqual(motion_schedule(route)[0], (2, "backward"))
        self.assertEqual(expected_checkpoints(route)[-1], Checkpoint("도착", 4.5, -2, -1, -90))
        vertical = parameters_for({"distance": 0, "target_y": 1})
        self.assertEqual(motion_schedule(vertical)[0], (1, "turn-left"))
        self.assertEqual(len(expected_checkpoints(vertical)), 2)

    def test_arc_can_turn_right(self):
        # 음수 회전각으로 원호를 그리면 오른쪽으로 이동한다.
        # −90°를 입력해 각속도가 음수이고 최종 Y 좌표가 −2/π m인지 확인한다.
        parameters = parameters_for({"scenario": "arc", "arc_angle": -90})
        self.assertLess(command_velocity("arc", parameters)[1], 0)
        self.assertAlmostEqual(expected_checkpoints(parameters)[-1].vertical_position, -2 / math.pi)

    def test_crossing_varies_across_both_legs(self):
        # 복합 주행의 두 직선 구간 모두에서 보행자가 나타날 수 있어야 한다.
        # 같은 난수 시드로 25개 횡단 계획을 만든다. 위치 분포와 진입 전·중앙 통과·이탈 후의 차단 상태를 확인한다.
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
        # 보행자가 1초에 횡단 구간에 진입하고 2.2초에 벗어나는 주행을 50 ms 간격으로 만든다.
        # direction은 전진(1)과 후진(−1), delay는 정지 명령부터 실측 속도가 0이 될 때까지의 초 단위 시간이다.
        observations = []
        crossing = {
            "center_x": 2.5 * direction,
            "center_y": 0,
            "normal_x": 0,
            "normal_y": 1,
            "entry_seconds": 1,
            "duration_seconds": 1.2,
        }
        # 20 Hz로 1초에 20번 측정한다. 아래 테스트의 32번 표본은 횡단 중앙인 1.6초에 해당한다.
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
        # 정지 반응 시간은 실제 움직임이 멈춘 표본을 기준으로 계산한다.
        # 전진과 후진에서 200 ms 정지와 재출발을 확인한다. 반응을 250 ms로 늦추거나 횡단 중 멈추지 않으면 실패해야 한다.
        for direction in (1, -1):
            report = evaluate_run(self.obstacle_run(direction, 0.2))
            self.assertEqual(verdict(report), "PASS")
            self.assertAlmostEqual(report["stopping"]["response_seconds"], 0.2)
            self.assertAlmostEqual(report["checkpoints"][-1]["sample_seconds"], 4.7)
        self.assertEqual(evaluate_run(self.obstacle_run(delay=0.25))["stopping"]["reason"], "정지 지연")
        self.assertEqual(verdict(evaluate_run(self.obstacle_run(delay=2))), "FAIL")

    def test_clearance_includes_intermediate_positions(self):
        # 보행자가 지나는 도중 단 한 번이라도 충돌 거리 안에 들어오면 실패해야 한다.
        # 중간 표본의 로봇과 보행자 간격을 0.301 m와 0.300 m로 바꾼다. 전자는 통과하고 후자는 충돌이다.
        for gap, expected in [(0.301, "PASS"), (0.30, "FAIL")]:
            record = self.obstacle_run()
            record["samples"][32]["pedestrian"]["x"] = 1 + gap
            self.assertEqual(verdict(evaluate_run(record)), expected)

    def test_observed_collision_takes_priority_over_missing_coordinates(self):
        # 일부 좌표가 누락돼도 다른 표본에서 확인된 충돌은 보고해야 한다.
        # 보행자 좌표를 하나 지우면 보류된다. 다른 시각에 실제 충돌을 추가하면 결과가 실패로 바뀌어야 한다.
        record = self.obstacle_run()
        del record["samples"][21]["pedestrian"]["x"]
        self.assertEqual(verdict(evaluate_run(record)), "INCOMPLETE")
        record["samples"][32]["pedestrian"]["x"] = 1.2
        report = evaluate_run(record)
        self.assertTrue(report["stopping"]["collision"])
        self.assertEqual(verdict(report), "FAIL")

    def test_stop_distance_boundary(self):
        # 정지 위치에서 횡단 지점까지 정확히 1.5 m가 남으면 통과한다.
        # 로봇이 멈춘 위치는 유지하고 횡단 지점을 바꾼다. 계산된 거리와 1.5 m, 1.49999 m에서의 판정을 대조한다.
        for distance, expected in [(1.5, "PASS"), (1.49999, "FAIL")]:
            record = self.obstacle_run()
            record["crossing"]["center_x"] = 1 + distance
            for item in record["samples"]:
                item["pedestrian"]["x"] = 1 + distance
            result = evaluate_run(record)
            self.assertAlmostEqual(result["stopping"]["stop_distance"], distance)
            self.assertEqual(verdict(result), expected)

    def test_stop_signal_boundary_and_validation(self):
        # 정지 신호는 설정한 지연 시간이 경과한 시점부터 전달돼야 한다.
        # 기본 지연 0과 200 ms 설정의 199·200 ms 경계를 확인한다. 허용 범위 밖의 값과 장애물 없는 지연 설정은 거절한다.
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
        # 지연 설정값만으로 충돌을 추정하면 실제 주행 결과와 달라질 수 있다.
        # 기록된 경로는 그대로 두고 설정만 1초 지연으로 바꾼다. 무충돌과 실측 반응 시간 50 ms가 유지돼야 한다.
        record = self.obstacle_run()
        record["parameters"]["stop_signal_delay_milliseconds"] = 1000
        stop = evaluate_run(record)["stopping"]
        self.assertFalse(stop["collision"])
        self.assertAlmostEqual(stop["response_seconds"], 0.05)

    def test_collision_is_measured_even_at_zero_delay(self):
        # 정지 신호를 즉시 전달했더라도 실제 좌표가 겹치면 실패해야 한다.
        # 지연 없이 보행자를 로봇 중심에서 0.25 m 떨어진 위치로 옮긴다. 충돌 표시와 전체 실패를 함께 확인한다.
        record = self.obstacle_run()
        record["samples"][32]["pedestrian"]["x"] = 1.25
        report = evaluate_run(record)
        self.assertTrue(report["stopping"]["collision"])
        self.assertEqual(verdict(report), "FAIL")

    def test_speed_uses_feedback_even_if_endpoint_is_correct(self):
        # 목표 위치를 정확히 통과해도 주행 중 선속도가 기준을 벗어날 수 있다.
        # 경로를 유지하며 정속 구간의 실측값 하나를 0.8 m/s로 바꾼다. 위치는 통과하지만 속도와 전체 결과는 실패해야 한다.
        record = self.obstacle_run()
        record["samples"][10]["measured_linear_speed"] = 0.8
        report = evaluate_run(record)
        self.assertTrue(all(point["verdict"] == "PASS" for point in report["checkpoints"]))
        self.assertEqual(report["speeds"]["linear_speed"]["verdict"], "FAIL")
        self.assertEqual(verdict(report), "FAIL")

    def test_angular_speed_each_observation_and_direction(self):
        # 회전은 각 표본의 속도와 방향을 모두 만족해야 한다.
        # 90°/s 기준으로 허용 경계, 평균만 90인 두 값, 반대 방향, 누락을 비교해 통과·실패·보류를 구분한다.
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
        # 서빙 중에도 잘못된 속도를 계속 유지하면 결함으로 검출해야 한다.
        # 설정은 90°/s로 두고 명령과 실측을 모두 80°/s로 유지한다. 정속 구간의 각속도 판정은 실패해야 한다.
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
        # 짧은 서빙 경로는 가감속만으로 끝날 수 있으므로 최고 속도를 검사한다.
        # 정속 표본과 평균이 없음을 확인한다. 누락·오래된 자세는 보류하고 명령 또는 실측이 상한을 넘으면 실패한다.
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
        # 고정 속도 전진 시험에는 충분한 길이의 정속 관측이 필요하다.
        # 10 ms 간격으로 8개를 넣어 첫 표본부터 마지막까지 70 ms만 확보한다. 80 ms가 안 되므로 판정을 보류한다.
        parameters = parameters_for({"scenario": "forward"})
        observations = [
            dict(sample(index / 100), commanded_forward_speed=1, measured_linear_speed=1)
            for index in range(8)
        ]
        self.assertEqual(
            evaluate_speeds(parameters, observations)["linear_speed"]["verdict"], "INCOMPLETE"
        )

    def test_moving_before_clear_or_failing_to_resume(self):
        # 보행자 횡단 중에는 정지를 유지하고 횡단이 끝나면 다시 주행해야 한다.
        # 정지 구간에 움직임을 넣은 기록과 이탈 후에도 속도가 0인 기록을 각각 만든다. 둘 다 실패해야 한다.
        record = self.obstacle_run()
        record["samples"][30]["measured_linear_speed"] = 0.1
        self.assertEqual(verdict(evaluate_run(record)), "FAIL")
        record = self.obstacle_run()
        for item in record["samples"][44:]:
            item["measured_linear_speed"] = 0
        self.assertEqual(verdict(evaluate_run(record)), "FAIL")

    def test_observation_gap_distinguishes_scheduler_and_pose(self):
        # 표본 수집이 늦은 경우와 오래된 위치를 다시 읽은 경우를 구분한다.
        # 표본 간격과 자세 수신 후 경과 시간을 따로 바꾼다. 80 ms까지 허용하고 초과한 항목에 따라 원인이 달라져야 한다.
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
        # 정지 검증이 끝난 뒤의 관측 공백은 앞서 측정한 정지 결과를 바꾸지 않는다.
        # 보행자 이탈 후 오래된 자세를 넣는다. 정지는 통과하고 전체는 보류된다. 앞선 충돌이 확인되면 실패가 우선이다.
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
        # 직진 중에만 발생한 자세 지연이 이미 끝난 회전의 판정을 바꾸면 안 된다.
        # 회전과 직진을 이어 붙이고 직진 중 한 표본을 100 ms 전 값으로 처리한다. 각속도는 통과하고 선속도만 보류한다.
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
        # 횡단 구간의 움직임과 보행자 위치가 연속해서 관측돼야 정지를 확인할 수 있다.
        # 표본 한 개를 통째로 지우거나 실측 속도와 보행자 정보 중 하나를 지운다. 각 경우 전체 판정은 보류여야 한다.
        recording = self.obstacle_run()
        del recording["samples"][23]
        self.assertEqual(verdict(evaluate_run(recording)), "INCOMPLETE")
        for name in ("measured_linear_speed", "pedestrian"):
            recording = self.obstacle_run()
            del recording["samples"][22][name]
            self.assertEqual(verdict(evaluate_run(recording)), "INCOMPLETE")


class ScenarioTests(unittest.TestCase):
    def test_six_scenarios(self):
        # 기본 주행 6종의 도착 자세와 종료 시각이 계획에 맞아야 한다.
        # 손으로 정한 시각·X·Y·방향과 계산된 마지막 검사 지점을 대조한다. 명령 목록도 같은 시각에 정지로 끝나야 한다.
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
        # 화면에 입력한 속력과 방향을 로봇이 받는 부호와 단위로 변환한다.
        # 후진은 음수 선속도, 우회전 60°/s는 −π/3 rad/s인지 본다. 기본 좌회전과 정지 명령도 대조한다.
        self.assertEqual(command_velocity("backward", {"linear_speed": 2}), (-2, 0))
        self.assertAlmostEqual(command_velocity("turn-right", {"angular_speed": 60})[1], -math.pi / 3)
        self.assertEqual(command_velocity("turn-left"), (0, math.pi / 2))
        self.assertEqual(command_velocity("stop"), (0, 0))

    def test_custom_timing(self):
        # 거리와 속도를 바꾸면 명령 전환 시각도 다시 계산해야 한다.
        # 첫 구간 1 m를 2 m/s로 이동하고 45°/s로 회전한다. 각 구간 종료 시각과 4초 후 도착 자세를 비교한다.
        parameters = parameters_for({"distance": 1, "linear_speed": 2, "angular_speed": 45})
        self.assertEqual(
            motion_schedule(parameters),
            [(0.5, "forward"), (2.5, "turn-left"), (3.5, "forward"), (4, "stop")],
        )
        self.assertEqual(expected_checkpoints(parameters)[-1], Checkpoint("도착", 4, 1, 2, 90))

    def test_lower_and_upper_limits(self):
        # 허용 범위의 양 끝값이 입력 단계에서 잘리지 않아야 한다.
        # 거리·선속도·각속도와 반복 횟수의 양 끝을 조합한다. 입력값은 유지하고 생략한 옵션에만 기본값이 채워져야 한다.
        for settings in [
            {"distance": 0.5, "linear_speed": 2, "angular_speed": 120, "repetitions": 1},
            {"distance": 4, "linear_speed": 0.5, "angular_speed": 30, "repetitions": 100},
        ]:
            self.assertEqual(
                parameters_for(settings),
                {"scenario": "route", "target_y": 2, "obstacle": False, **settings},
            )

    def test_invalid_input(self):
        # 잘못된 주행 조건을 정상 입력으로 처리하면 안 된다.
        # 잘못된 자료형, 미지원 동작, 범위 초과, 숫자가 아닌 값과 정수가 아닌 반복 횟수를 각각 넣어 예외를 확인한다.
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
        # 정지 상태는 시작과 끝이 같아도 중간에 이탈하면 실패다.
        # 1초 동안 정지한 기록에 0.16 m 이탈을 넣어 실패를 확인한다. 이탈 표본을 지우면 100 ms 공백으로 보류돼야 한다.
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
        # 정지 중 회전이나 이동이 관측되면 일부 정보가 없어도 실패다.
        # 각속도를 0.01로 바꾸면 실패, 누락시키면 보류다. 관측 공백과 실측 이동이 함께 있으면 실패가 우선이다.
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
        # 목표 시각에서 표본이 얼마나 떨어져도 되는지 경계를 검사한다.
        # 1초 검사 지점에 79·80·81 ms 늦은 표본을 각각 제출한다. 80 ms까지 통과하고 81 ms는 보류해야 한다.
        point = Checkpoint("정지", 1, 0, 0, 0)
        for seconds, expected in [(1.079, "PASS"), (1.080, "PASS"), (1.081, "INCOMPLETE")]:
            self.assertEqual(evaluate_checkpoint(point, [sample(seconds)])["verdict"], expected)

    def test_pose_age_independent_of_sampling(self):
        # 표본 시각이 정확해도 그 안의 위치 정보는 오래됐을 수 있다.
        # 수집 시각은 유지한 채 한 위치의 수신 후 경과 시간을 81 ms로 지정한다. 해당 기록을 통과시키면 안 된다.
        record = reference_run()
        record["samples"][1]["pose_age_seconds"] = 0.081
        self.assertEqual(verdict(evaluate_run(record)), "INCOMPLETE")

    def test_rounding_never_changes_verdict(self):
        # 표시 자릿수로 반올림하기 전에 원래 측정값으로 허용 오차를 비교한다.
        # 위치 0.15 m와 방향 3° 경계는 통과한다. 각각 0.00001 m, 0.0001° 더 벗어나면 실패해야 한다.
        point = Checkpoint("경계", 0, 3, 0, 90)
        self.assertEqual(evaluate_checkpoint(point, [sample(0, 3.15, 0, 93)])["verdict"], "PASS")
        for observation in [sample(0, 3.15001, 0, 90), sample(0, 3, 0, 93.0001)]:
            self.assertEqual(evaluate_checkpoint(point, [observation])["verdict"], "FAIL")

    def test_invalid_measurement(self):
        # 좌표는 실제 거리를 계산할 수 있는 유한한 숫자여야 한다.
        # 정상 기록의 X 좌표를 논리값, 빈 값, 무한대, 숫자가 아닌 값으로 바꿔 평가 전에 거절하는지 확인한다.
        for invalid in [True, None, float("inf"), float("nan")]:
            record = reference_run()
            record["samples"][1]["horizontal_position"] = invalid
            with self.assertRaises(ValueError):
                evaluate_run(record)

    def test_summary_excludes_unknown_errors_only(self):
        # 판정 통계와 측정 오차 통계의 분모가 다름을 확인한다.
        # 통과·실패·보류 각 1건으로 통과율은 1/3이어야 한다. 오차 통계에는 측정된 0과 0.2만 쓰고 전부 누락이면 빈 결과를 반환한다.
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
        # 실시간 검증 중 통신이 끊기면 다른 실험의 기록을 이어 받지 않아야 한다.
        # 실험 접수 후 같은 번호의 연결 중단 응답을 돌려준다. 자동 검증이 중단 사유를 담은 예외로 끝나는지 본다.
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
        # 반복 주행 묶음의 회차와 저장된 판정을 모두 검증한다.
        # 정상 2회 묶음에서 누락·중복·다른 실험 번호를 각각 시험한다. 마지막으로 실제 좌표만 바꿔 저장 판정과의 불일치를 검출한다.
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
