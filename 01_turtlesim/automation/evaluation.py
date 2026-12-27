"""시뮬레이터나 웹 서버 없이도 같은 기록을 다시 판정하는 독립적인 기준."""

from dataclasses import dataclass, replace
from math import ceil, cos, degrees, hypot, isfinite, radians, sin
from statistics import fmean, pstdev

from restaurant import ROBOT_HALF_SIZE, blocked, plan_for, table_plan
from scenarios import SPEED_TOLERANCE, STOPPING, parameters_for


# 검사 지점 하나에 이름, 검사할 시각, 목표 가로·세로 위치와 방향을 묶는다. 실행 도중 기준이 바뀌지 않게 고정한다.
@dataclass(frozen=True)
class Checkpoint:
    name: str
    elapsed_seconds: float
    horizontal_position: float
    vertical_position: float
    heading_degrees: float


def expected_checkpoints(parameters):
    """제어 프로그램의 명령표를 참조하지 않고 기하학적 목표 좌표와 시각을 계산한다."""
    scenario = parameters["scenario"]
    if scenario == "arc":
        radius = parameters["linear_speed"] / radians(parameters["angular_speed"])
        sweep = parameters["arc_angle"]
        turned = abs(sweep) / parameters["angular_speed"]

        def arc_point(name, heading, seconds):
            angle = radians(abs(heading))
            vertical = radius * (1 - cos(angle))
            return Checkpoint(
                name, seconds, radius * sin(angle), vertical if heading > 0 else -vertical, heading
            )

        return [
            arc_point("중간", sweep / 2, turned / 2),
            arc_point("도착", sweep, turned),
            arc_point("정지", sweep, turned + 0.5),
        ]
    if scenario == "stop":
        return [Checkpoint("정지 유지", 1, 0, 0, 0)]
    if scenario in ("left", "right"):
        angle = parameters["angle"]
        duration = angle / parameters["angular_speed"]
        heading = angle if scenario == "left" else -angle
        return [
            Checkpoint("회전", duration, 0, 0, heading),
            Checkpoint("정지", duration + 0.5, 0, 0, heading),
        ]
    distance = parameters["distance"]
    duration = abs(distance) / parameters["linear_speed"]
    if scenario == "route" and parameters["target_y"] != 0:
        vertical = parameters["target_y"]
        heading = 90 if vertical > 0 else -90
        turned = duration + 90 / parameters["angular_speed"]
        return [
            *(
                [Checkpoint("직진" if distance > 0 else "후진", duration, distance, 0, 0)]
                if distance
                else []
            ),
            Checkpoint("회전", turned, distance, 0, heading),
            Checkpoint(
                "도착",
                turned + abs(vertical) / parameters["linear_speed"] + 0.5,
                distance,
                vertical,
                heading,
            ),
        ]
    position = -distance if scenario == "backward" else distance
    return [
        Checkpoint("이동", duration, position, 0, 0),
        Checkpoint("정지", duration + 0.5, position, 0, 0),
    ]


# 단위는 미터(m)와 도(°)다. 허용 한계와 같은 값은 통과다.
POSITION_TOLERANCE = 0.15
HEADING_TOLERANCE_DEGREES = 3
# 제어 주기 사이의 공백과 마지막 자세를 받은 뒤의 경과 시간을 각각 검사한다.
MAXIMUM_SAMPLE_GAP_SECONDS = 0.08
# 속도 명령 변경 직후의 응답 대기 시간은 관측 공백 기준과 독립적이다.
STABLE_COMMAND_SECONDS = 0.08


def observation_gap(previous_seconds, sample):
    """타이머 실행 지연과 자세 수신 지연을 구분한다. 80 ms와 같은 값은 허용한다."""
    interval = sample["elapsed_seconds"] - previous_seconds
    age = sample.get("pose_age_seconds", 0)
    delayed = interval > MAXIMUM_SAMPLE_GAP_SECONDS + 1e-12
    stale = age > MAXIMUM_SAMPLE_GAP_SECONDS
    if not (delayed or stale):
        return None
    return {
        "cause": "both" if delayed and stale else "stale_pose" if stale else "sampling_delay",
        "elapsed_seconds": sample["elapsed_seconds"],
        "sample_interval_seconds": interval,
        "pose_age_seconds": age,
        "limit_seconds": MAXIMUM_SAMPLE_GAP_SECONDS,
    }


def validate_samples(samples, duration):
    """수집 실패를 주행 실패로 오인하지 않도록 먼저 기록의 형식을 확인한다."""
    if not isinstance(samples, list) or not samples:
        raise ValueError("측정 기록이 없습니다.")
    previous_seconds = -1
    for sample in samples:
        if not isinstance(sample, dict):
            raise TypeError("표본 형식이 잘못되었습니다.")
        age = sample.get("pose_age_seconds", 0)
        if type(age) not in (int, float) or not isfinite(age) or age < 0:
            raise ValueError("자세 수신 경과 시간이 잘못되었습니다.")
        # 한 표본에는 시각 하나, 수신 자세 세 값, 명령 속도 두 값이 있어야 한다.
        for field in (
            "elapsed_seconds",
            "horizontal_position",
            "vertical_position",
            "heading_degrees",
            "commanded_forward_speed",
            "commanded_radians_per_second",
        ):
            value = sample.get(field)
            # 빈 값, 참·거짓, 무한대 등은 거리 계산에 넣지 않는다. 기록 형식 오류로 먼저 알린다.
            if type(value) not in (int, float) or not isfinite(value):
                raise ValueError(f"측정값이 없거나 유효하지 않습니다. {field}")
        # 중복 시각과 역순 기록을 거른다. 순서를 임의로 정렬하면 수집 단계의 오류가 가려진다.
        if sample["elapsed_seconds"] <= previous_seconds or sample["elapsed_seconds"] < 0:
            raise ValueError("경과 시간이 순서대로 증가하지 않습니다.")
        previous_seconds = sample["elapsed_seconds"]
    # 주행이 시작되고 0.1초 이내의 기록이 있어야 하며 마지막 정지 관측 시각까지 수집해야 한다.
    if samples[0]["elapsed_seconds"] > 0.1 or samples[-1]["elapsed_seconds"] + 1e-12 < duration:
        raise ValueError("주행 시작 또는 종료 기록이 없습니다.")


def evaluate_checkpoint(checkpoint, samples):
    # 수집 주기가 미세하게 달라질 수 있어 목록 순번 대신 목표 시각과의 거리로 표본을 선택한다.
    def time_difference(sample):
        return abs(sample["elapsed_seconds"] - checkpoint.elapsed_seconds)

    # 예를 들어 4초의 후보가 3.96초와 4.01초라면 후자를 사용한다. 거리가 같으면 먼저 나온 표본을 고른다.
    measured = min(samples, key=time_difference)
    # 80밀리초를 넘으면 이 지점의 판정을 보류한다. 1e-12는 소수 계산으로 인한 경계값 흔들림만 흡수한다.
    # 수신 자세가 오래된 경우에도 판정을 보류한다.
    if (
        time_difference(measured) > MAXIMUM_SAMPLE_GAP_SECONDS + 1e-12
        or measured.get("pose_age_seconds", 0) > MAXIMUM_SAMPLE_GAP_SECONDS
    ):
        return {"name": checkpoint.name, "verdict": "INCOMPLETE"}

    # hypot은 가로·세로 차이로 두 점 사이의 직선거리를 계산한다. 예를 들어 차이가 3 m, 4 m이면 거리는 5 m이다.
    position_error = hypot(
        measured["horizontal_position"] - checkpoint.horizontal_position,
        measured["vertical_position"] - checkpoint.vertical_position,
    )
    # 방향은 원을 따라 비교한다. 예를 들어 359도와 1도의 차이는 2도다.
    difference = measured["heading_degrees"] - checkpoint.heading_degrees
    # 차이를 −180° 이상 180° 미만으로 바꾼 뒤 부호를 제거한다. 방향 오차는 항상 0~180°다.
    heading_error = abs((difference + 180) % 360 - 180)
    # 위치와 방향을 독립적으로 비교한다. 둘 중 하나라도 기준을 초과하면 이 지점에서 실패다.
    passed = (
        position_error <= POSITION_TOLERANCE + 1e-12
        and heading_error <= HEADING_TOLERANCE_DEGREES + 1e-12
    )
    return {
        "name": checkpoint.name,
        "sample_seconds": measured["elapsed_seconds"],
        "position_error": position_error,
        "heading_error_degrees": heading_error,
        "verdict": "PASS" if passed else "FAIL",
    }


def evaluate_speeds(parameters, samples):
    """속도 명령이 유지된 구간에서만 설정과 수신 속도를 비교한다. 각속도는 도/초로 환산한다."""
    comparisons = {}
    delivery = parameters["scenario"] == "delivery"
    for setting, command, measurement, unit in (
        ("linear_speed", "commanded_forward_speed", "measured_linear_speed", "m/s"),
        ("angular_speed", "commanded_radians_per_second", "measured_angular_speed", "°/s"),
    ):
        if setting not in parameters:
            continue
        angular = setting == "angular_speed"
        factor = degrees(1) if angular else 1
        target = parameters[setting]
        peak = max(abs(item[command]) for item in samples) * factor
        # 직선 서빙 등 회전이 없는 경로는 각속도를 시험한 것으로 집계하지 않는다.
        if not peak and (
            delivery or (angular and parameters["scenario"] == "route" and not parameters["target_y"])
        ):
            continue
        measured = []
        stable = []
        missing = False
        previous = None
        changed_at = 0
        for item in samples:
            requested = item[command]
            # 보호 정지를 명령한 표본도 직전까지 움직인 축의 검증에 포함한다.
            active = bool(previous or requested)
            if requested != previous:
                changed_at = item["elapsed_seconds"]
                previous = requested
            actual = item.get(measurement)
            if type(actual) not in (float, int) or not isfinite(actual):
                missing = True
                continue
            if item.get("pose_age_seconds", 0) > MAXIMUM_SAMPLE_GAP_SECONDS:
                # 직진 중 오래된 자세 한 건으로 별도 구간의 회전 시험까지 무효화하지 않는다.
                # 전체 매장 주행의 무충돌 판정은 어느 구간의 공백이든 별도로 보류한다.
                if not delivery or active or actual:
                    missing = True
                continue
            magnitude = abs(actual) * factor
            measured.append(magnitude)
            # 명령 변경 직후에는 직전 속도가 수신될 수 있다. 가감속 구간은 최고 속도만 검사한다.
            if (
                not requested
                or item["elapsed_seconds"] - item.get("pose_age_seconds", 0) - changed_at
                < STABLE_COMMAND_SECONDS - 1e-9
            ):
                continue
            # 서빙은 목표 근처에서 매 주기 속도를 줄인다. 같은 명령이 80 ms 이상
            # 유지됐다면 감속 중으로 간주하지 않아 잘못된 정속 명령도 검출한다.
            stable.append(-magnitude if angular and actual * requested < 0 else magnitude)

        tolerance = target * SPEED_TOLERANCE
        failed = peak > target + tolerance + 1e-9 or (
            not delivery and peak > 0 and abs(peak - target) > tolerance + 1e-9
        )
        if measured and max(measured) > target + tolerance + 1e-9:
            failed = True
        if any(abs(value - target) > tolerance + 1e-9 for value in stable):
            failed = True
        # 짧은 서빙은 정속에 이르기 전에 감속한다. 이때는 명령·실측 상한만 판정한다.
        # 피드백 누락이나 오래된 수신값, 정속을 요구하는 동작 시험은 여전히 보류한다.
        incomplete = missing or not measured or (not delivery and not stable)
        outcome = "FAIL" if failed else "INCOMPLETE" if incomplete else "PASS"
        comparisons[setting] = {
            "unit": unit,
            "expected": target,
            "commanded_peak": peak,
            "measured_peak": max(measured, default=None),
            "stable_samples": len(stable),
            "measured_mean": fmean(stable) if stable else None,
            "maximum_error": max((abs(value - target) for value in stable), default=None),
            "tolerance": tolerance,
            "verdict": outcome,
        }
    return comparisons


def evaluate_crossing(samples, crossing):
    """주행 명령과 별개로 보행자의 실제 좌표와 수신 속도를 이용해 정지를 판정한다."""
    result = {
        "minimum_clearance": None,
        "response_seconds": None,
        "stop_distance": None,
        "collision": False,
    }

    def finish(outcome, reason):
        return {**result, "verdict": outcome, "reason": reason}

    inside = []
    distances = []
    previous = 0
    if not crossing:
        return finish("INCOMPLETE", "횡단 정보 없음")
    if not isinstance(crossing, dict):
        raise TypeError("횡단 정보 형식이 잘못되었습니다.")
    # 신호 지연 설정과 무관하게 실제로 두 중심이 접촉했는지 좌표로 계산한다.
    missing_coordinates = False
    for item in samples:
        person = item.get("pedestrian")
        if person is not None and not isinstance(person, dict):
            raise TypeError("보행자 표본 형식이 잘못되었습니다.")
        if not person or not person.get("visible", True):
            continue
        if any(
            type(person.get(axis)) not in (int, float) or not isfinite(person[axis])
            for axis in ("x", "y")
        ):
            # 이전 표본의 누락이 이후에 실제로 관측한 충돌을 가리지 않도록 끝까지 검사한다.
            missing_coordinates = True
            continue
        separation = hypot(
            person["x"] - item["horizontal_position"], person["y"] - item["vertical_position"]
        )
        distances.append(separation)
        if separation <= STOPPING["collision_distance"] + 1e-12:
            result.update(
                collision=True, minimum_clearance=separation, collision_seconds=item["elapsed_seconds"]
            )
            return finish("FAIL", "보행자 충돌")
    if missing_coordinates:
        return finish("INCOMPLETE", "보행자 좌표 누락")
    resumed = False
    for index, item in enumerate(samples):
        person = item.get("pedestrian")
        # 횡단 이후 재출발을 확인했고 보행자도 시야를 벗어났다면 정지 시험은 끝났다.
        # 전 구간의 충돌 검사는 위에서, 관측 공백 검사는 evaluate_run에서 독립적으로 수행한다.
        if resumed and person and not person.get("visible", True):
            break
        if (
            not person
            and "segment" in crossing
            and item["elapsed_seconds"] < (crossing.get("entry_seconds") or 0)
        ):
            previous = item["elapsed_seconds"]
            continue
        if not person:
            return finish("INCOMPLETE", "보행자 기록 누락")
        values = [
            person.get("x"),
            person.get("y"),
            item.get("measured_linear_speed"),
            item.get("measured_angular_speed"),
        ]
        if any(type(value) not in (int, float) or not isfinite(value) for value in values):
            return finish("INCOMPLETE", "속도 또는 좌표 누락")
        if observation_gap(previous, item):
            return finish("INCOMPLETE", "관측 공백")
        previous = item["elapsed_seconds"]
        # 제어 노드의 blocking 플래그를 정답으로 사용하지 않고 횡단 지점으로부터 다시 계산한다.
        offset = (person["x"] - crossing["center_x"]) * crossing["normal_x"] + (
            person["y"] - crossing["center_y"]
        ) * crossing["normal_y"]
        if -STOPPING["half_width"] - 1e-9 <= offset < STOPPING["half_width"] - 1e-9:
            inside.append(index)
        elif inside and item["measured_linear_speed"]:
            resumed = True
    if (
        not distances
        or not inside
        or inside[-1] + 1 >= len(samples)
        or inside[-1] - inside[0] + 1 != len(inside)
    ):
        return finish("INCOMPLETE", "횡단 구간 미확인")
    occupied = samples[inside[0] : inside[-1] + 1]
    exit_seconds = samples[inside[-1] + 1]["elapsed_seconds"]
    entry_seconds = occupied[0]["elapsed_seconds"]
    result.update(
        entry_seconds=entry_seconds, exit_seconds=exit_seconds, minimum_clearance=min(distances)
    )
    if abs(exit_seconds - entry_seconds - crossing["duration_seconds"]) > MAXIMUM_SAMPLE_GAP_SECONDS:
        return finish("INCOMPLETE", "횡단 시간 불일치")
    if not any(item["measured_linear_speed"] for item in samples[: inside[0] + 1]):
        return finish("FAIL", "진입 전 주행 미확인")
    stopped = next(
        (
            index
            for index, item in enumerate(occupied)
            if item["measured_linear_speed"] == item["measured_angular_speed"] == 0
        ),
        None,
    )
    if stopped is None:
        return finish("FAIL", "정지 미확인")
    start = occupied[stopped]
    result["response_seconds"] = start["elapsed_seconds"] - entry_seconds
    result["stop_distance"] = hypot(
        crossing["center_x"] - start["horizontal_position"],
        crossing["center_y"] - start["vertical_position"],
    )
    if result["stop_distance"] + 1e-12 < STOPPING["stop_distance"]:
        return finish("FAIL", "정지 거리 부족")
    if result["response_seconds"] > STOPPING["response_seconds"] + 1e-12:
        return finish("FAIL", "정지 지연")
    if exit_seconds - start["elapsed_seconds"] + 1e-12 < STOPPING["hold_seconds"]:
        return finish("FAIL", "정지 유지 부족")
    for item in occupied[stopped:]:
        if (
            item["measured_linear_speed"]
            or item["measured_angular_speed"]
            or item["commanded_forward_speed"]
            or item["commanded_radians_per_second"]
            or any(
                item[field] != start[field]
                for field in ("horizontal_position", "vertical_position", "heading_degrees")
            )
        ):
            return finish("FAIL", "횡단 중 재출발")
    if not resumed:
        return finish("FAIL", "재출발 미확인")
    return finish("PASS", "정지 후 재출발")


def stationary_speed_verdict(samples):
    """정지 구간에서는 명령 대신 실측 속도를 확인한다. 누락된 값은 0이 아니다."""
    result = "PASS"
    for item in samples:
        for field in ("measured_linear_speed", "measured_angular_speed"):
            value = item.get(field)
            if type(value) not in (int, float) or not isfinite(value):
                result = "INCOMPLETE"
            elif value != 0:
                return "FAIL"
    return result


def evaluate_run(recording):
    """화면, 저장 기록, 터미널에서 모두 이 함수를 사용한다. 반올림은 표시할 때만 한다."""
    # 수동 주행이나 진행 중인 주행은 자동 경로의 시작·종료 조건을 만족하지 않으므로 평가에서 제외한다.
    if recording["status"] != "completed":
        raise ValueError("자동 주행이 끝나지 않았습니다.")
    samples = recording["samples"]
    parameters = parameters_for(recording.get("parameters", {}))
    layout = parameters.get("layout")
    delivery = parameters["scenario"] == "delivery"
    guard = recording.get("guard")
    if delivery:
        # 서빙은 시간표 대신 목표 위치와 최종 정렬 각도를 검사한다.
        if parameters.get("random_table"):
            selected = recording.get("plan")
            if not isinstance(selected, dict):
                raise ValueError("랜덤 주행의 목적지 정보가 없습니다.")
            plan = table_plan(layout, selected.get("table_number"), selected.get("service_side"))
        else:
            plan = plan_for(parameters)
        validate_samples(samples, 0)
        targets = [
            Checkpoint(
                "서빙",
                samples[-1]["elapsed_seconds"],
                *plan["path"][-1],
                plan["heading"],
            )
        ]
    else:
        targets = expected_checkpoints(parameters)
        validate_samples(samples, 0 if guard else targets[-1].elapsed_seconds)
    report = {
        "speeds": evaluate_speeds(parameters, samples),
        "position_tolerance": POSITION_TOLERANCE,
        "heading_tolerance_degrees": HEADING_TOLERANCE_DEGREES,
    }
    if parameters.get("random_table"):
        report["table_number"] = plan["table_number"]
    if layout or parameters.get("obstacle") or parameters["scenario"] == "stop":
        previous_seconds = 0
        for sample in samples:
            gap = observation_gap(previous_seconds, sample)
            if gap:
                report["observation_gap"] = gap
                break
            previous_seconds = sample["elapsed_seconds"]
    if layout:
        # 제어 노드가 정지 명령을 내렸는지와 별개로 실제 수신한 모든 이동 선분을 확인한다.
        previous = (0, 0)
        collision = None
        for sample in samples:
            position = (sample["horizontal_position"], sample["vertical_position"])
            collision = blocked(layout, previous, position, ROBOT_HALF_SIZE + 1e-7)
            if collision:
                break
            previous = position
        report["safety"] = {
            "collision": collision,
            "guard": guard,
            "verdict": "FAIL"
            if guard or collision
            else "INCOMPLETE"
            if "observation_gap" in report
            else "PASS",
        }
    stopping = None
    if parameters.get("obstacle"):
        stopping = evaluate_crossing(samples, recording.get("crossing"))
        report["stopping"] = stopping
        if stopping["collision"] and layout:
            report["safety"].update(collision="pedestrian", verdict="FAIL")
        # 시간 기반 경로에서는 신호를 기다리며 이동한 시간을 정지 시간에 더하지 않는다.
        # 정지 반응과 거리 판정은 지연을 빼지 않고 실제 진입 시점부터 측정한다.
        if not delivery and "entry_seconds" in stopping:
            expected_signal = (
                stopping["entry_seconds"] + parameters["stop_signal_delay_milliseconds"] / 1000
            )
            pause = max(0, stopping["exit_seconds"] - expected_signal)
            targets = [
                replace(point, elapsed_seconds=point.elapsed_seconds + pause)
                if point.elapsed_seconds > expected_signal
                else point
                for point in targets
            ]
    # 횡단 기록이 끊기면 대기 시간을 알 수 없어 원래 시각의 좌표로 실패 처리할 수 없다.
    timing_unknown = (
        not delivery
        and stopping is not None
        and stopping["verdict"] == "INCOMPLETE"
        and "entry_seconds" not in stopping
    )
    points = [
        {"name": point.name, "verdict": "INCOMPLETE"}
        if timing_unknown
        else evaluate_checkpoint(point, samples)
        for point in targets
    ]
    if delivery and points[0]["verdict"] != "INCOMPLETE":
        # 도착 후 마지막 0.4초의 실측 속도가 모두 0이어야 한다.
        settled = [
            sample
            for sample in samples
            if sample["elapsed_seconds"] >= samples[-1]["elapsed_seconds"] - 0.4
        ]
        stationary = stationary_speed_verdict(settled)
        if not 0.4 <= samples[-1]["elapsed_seconds"] < 120:
            points[0]["verdict"] = "FAIL"
        elif points[0]["verdict"] == "PASS":
            points[0]["verdict"] = stationary
    if parameters["scenario"] == "stop":
        # 마지막에 원점으로 돌아와도 중간에 실제 움직임이 관측됐다면 실패다.
        # 한 구간의 공백 때문에 다른 구간의 실패까지 보류하지 않는다.
        fresh = [
            item for item in samples if item.get("pose_age_seconds", 0) <= MAXIMUM_SAMPLE_GAP_SECONDS
        ]
        if fresh:
            observations = [
                evaluate_checkpoint(Checkpoint("정지 유지", item["elapsed_seconds"], 0, 0, 0), [item])
                for item in fresh
            ]
            point = observations[-1].copy()
            for field in ("position_error", "heading_error_degrees"):
                point[field] = max(item[field] for item in observations)
            point["verdict"] = stationary_speed_verdict(fresh)
            if any(item["verdict"] == "FAIL" for item in observations):
                point["verdict"] = "FAIL"
            if "observation_gap" in report and point["verdict"] != "FAIL":
                point["verdict"] = "INCOMPLETE"
            points = [point]
    return {**report, "checkpoints": points}


def verdict(report):
    outcomes = {point["verdict"] for point in report["checkpoints"]}
    if "observation_gap" in report:
        outcomes.add("INCOMPLETE")
    if "stopping" in report:
        outcomes.add(report["stopping"]["verdict"])
    if "safety" in report:
        if report["safety"]["verdict"] == "FAIL":
            return "FAIL"
        outcomes.add(report["safety"]["verdict"])
    outcomes.update(speed["verdict"] for speed in report.get("speeds", {}).values())
    if "FAIL" in outcomes:
        return "FAIL"
    return "INCOMPLETE" if "INCOMPLETE" in outcomes else "PASS"


def summarize(reports):
    """회차마다 가장 큰 위치·방향 오차를 뽑아 반복 실행 간 편차를 구한다."""
    counts = {"PASS": 0, "FAIL": 0, "INCOMPLETE": 0}
    errors = {"position_error": [], "heading_error_degrees": []}
    for report in reports:
        outcome = verdict(report)
        counts[outcome] += 1
        # 판정 보류는 별도로 세고, 누락된 오차를 0으로 계산하지 않는다.
        if outcome != "INCOMPLETE" and all("position_error" in point for point in report["checkpoints"]):
            for field, values in errors.items():
                values.append(max(point[field] for point in report["checkpoints"]))

    summary = {"counts": counts, "pass_rate": counts["PASS"] / len(reports) if reports else None}
    for field, values in errors.items():
        # 95백분위수는 오름차순으로 정렬한 뒤 누적 비율이 95%에 닿는 첫 값이다.
        summary[field] = (
            None
            if not values
            else {
                "mean": fmean(values),
                "maximum": max(values),
                "standard_deviation": pstdev(values),
                "percentile_95": sorted(values)[ceil(0.95 * len(values)) - 1],
            }
        )
    return summary
