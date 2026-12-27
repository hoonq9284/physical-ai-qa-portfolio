"""Turtlesim 가상 보행자가 경로를 가로지르는 시점과 위치를 구한다."""

import math
import random

from restaurant import SERVICE_OFFSETS, blocked, table_plan
from scenarios import STOPPING


def crossing_segments(parameters, plan):
    """회전 구간을 빼고 가로지를 수 있는 각 구간의 양 끝과 시작 시간을 반환한다."""
    if plan:
        for index in range(1, len(plan["path"])):
            yield index, plan["path"][index - 1], plan["path"][index], None
        return
    if parameters["scenario"] == "arc":
        radius = parameters["linear_speed"] / math.radians(parameters["angular_speed"])
        length = radius * abs(math.radians(parameters["arc_angle"]))
        yield 0, (0, 0), (length, 0), 0
        return
    horizontal = parameters["distance"] * (-1 if parameters["scenario"] == "backward" else 1)
    yield 0, (0, 0), (horizontal, 0), 0
    if parameters.get("target_y"):
        start = abs(horizontal) / parameters["linear_speed"] + 90 / parameters["angular_speed"]
        yield 1, (horizontal, 0), (horizontal, parameters["target_y"]), start


def crossing_candidates(parameters, plan):
    # 로봇 중심에서 횡단 지점까지의 직선거리로 측정한다. 제어·수신 지연을 고려해 조금 일찍 정지한다.
    speed = parameters["linear_speed"]
    lead = STOPPING["stop_distance"] + STOPPING["reaction_margin"]
    arc = parameters["scenario"] == "arc"
    if arc:
        radius = speed / math.radians(parameters["angular_speed"])
        if 2 * radius < lead:
            raise ValueError("1.5 m 전 정지를 위해 곡선 반경을 늘려 주세요.")
        # 원호에서는 두 점 사이 직선거리(현)를 이동 거리(호)로 변환한다.
        lead = 2 * radius * math.asin(lead / (2 * radius))

    candidates = []
    for index, start, end, seconds in crossing_segments(parameters, plan):
        length = math.dist(start, end)
        first = lead + 0.20
        last = length - 0.10
        if last < first:
            continue
        for step in range(41):
            along = first + (last - first) * step / 40
            if arc:
                sign = math.copysign(1, parameters["arc_angle"])
                angle = along / radius
                center = (radius * math.sin(angle), sign * radius * (1 - math.cos(angle)))
                normal = (-sign * math.sin(angle), math.cos(angle))
            else:
                tangent = tuple((end[axis] - start[axis]) / length for axis in (0, 1))
                center = tuple(start[axis] + along * tangent[axis] for axis in (0, 1))
                normal = (-tangent[1], tangent[0])
            ends = [
                tuple(center[axis] + side * normal[axis] * 0.65 for axis in (0, 1)) for side in (-1, 1)
            ]
            if not blocked(parameters.get("layout"), *ends, 0.06):
                candidates.append((index, center, normal, seconds, along, length))
    return candidates, lead


def choose_crossing(parameters, generator=random, plan=None):
    candidates, lead = crossing_candidates(parameters, plan)
    speed = parameters["linear_speed"]
    if not candidates:
        raise ValueError(
            "1.5 m 전 정지를 시험할 통로가 없습니다. 주행 구간을 늘리거나 장애물을 꺼 주세요."
        )
    index, center, normal, seconds, along, length = generator.choice(candidates)
    side = generator.choice([-1, 1])
    # 정지하지 않고 진행할 때 보행자와 만나는 시각이 횡단 중간이 되도록 한다.
    # 정상 및 결함 주행에 같은 보행자 궤적을 사용한다.
    return {
        "center_x": center[0],
        "center_y": center[1],
        "normal_x": normal[0] * side,
        "normal_y": normal[1] * side,
        "segment": index,
        "trigger_distance": length - along + lead,
        "entry_seconds": None if seconds is None else seconds + (along - lead) / speed,
        "duration_seconds": 2 * lead / speed,
    }


def pedestrian_at(crossing, seconds):
    # 로봇이 멈춰 있어도 보행자는 계속 움직인다.
    fraction = (seconds - crossing["entry_seconds"]) / crossing["duration_seconds"]
    offset = (2 * fraction - 1) * STOPPING["half_width"]
    return {
        "x": crossing["center_x"] + offset * crossing["normal_x"],
        "y": crossing["center_y"] + offset * crossing["normal_y"],
        "blocking": 0 <= fraction < 1,
        "visible": abs(offset) <= 0.65,
    }


def stop_signal_due(entry_seconds, elapsed_seconds, delay_milliseconds):
    """보행자를 발견한 시점과 제어기에 정지 신호가 도달하는 시점을 분리한다."""
    return elapsed_seconds + 1e-12 >= entry_seconds + delay_milliseconds / 1000


def eligible_table_plans(parameters):
    """출발대에 가까운 면부터 확인한다. 테이블마다 한 경로만 남겨 선택 확률을 같게 한다."""
    layout = parameters["layout"]
    plans = []
    for number, table in enumerate(layout["tables"], 1):

        def distance_from_origin(side, table=table):
            horizontal, vertical = SERVICE_OFFSETS[side]
            return math.hypot(table["x"] + horizontal, table["y"] + vertical)

        for side in sorted(SERVICE_OFFSETS, key=distance_from_origin):
            try:
                plan = table_plan(layout, number, side)
            except ValueError:
                continue
            # 횡단 지점을 고를 수 없는 짧은 경로는 건너뛰고 다른 면을 확인한다.
            if parameters.get("obstacle"):
                candidates, _ = crossing_candidates(parameters, plan)
                if not candidates:
                    continue
            plans.append(plan)
            break
    if not plans:
        if parameters.get("obstacle"):
            raise ValueError("횡단 가능한 경로가 없습니다. 장애물을 끄거나 테이블 배치를 변경하세요.")
        raise ValueError("접근할 수 있는 테이블이 없습니다. 배치를 확인하세요.")
    return plans


def select_table(plans, previous_table=None, generator=random):
    """여러 후보가 있을 때는 바로 전 회차와 다른 테이블로 간다."""
    choices = [plan for plan in plans if plan["table_number"] != previous_table]
    return generator.choice(choices or plans)
