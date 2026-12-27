"""매장 좌표는 출발대 중심이 원점이다. 가로와 세로의 단위는 모두 미터다."""

import heapq
import math

# 방향에 무관하게 로봇을 감싸는 정사각형을 사용한다. 계획 시 양쪽에 여유를 추가한다.
ROBOT_HALF_SIZE = 0.20
PLANNING_MARGIN = 0.12
TABLE_HALF_SIZE = 0.50
BUFFER = ROBOT_HALF_SIZE + PLANNING_MARGIN
MAXIMUM_TABLES = 12


def check_layout(layout):
    """벽과 테이블 사이의 통로를 확보하면 모든 테이블의 네 면에 접근할 수 있다."""
    if not isinstance(layout, dict) or set(layout) != {"width", "height", "tables"}:
        raise ValueError("매장 크기와 테이블 좌표가 필요합니다.")
    width, height, tables = layout["width"], layout["height"], layout["tables"]
    if any(type(value) not in (float, int) or not 4 <= value <= 10 for value in (width, height)):
        raise ValueError("매장 가로와 세로는 각각 4~10 m입니다.")
    if not isinstance(tables, list) or len(tables) > MAXIMUM_TABLES:
        raise ValueError("테이블은 최대 12개까지 배치할 수 있습니다.")
    for index, table in enumerate(tables):
        if (
            not isinstance(table, dict)
            or set(table) != {"x", "y"}
            or any(type(value) not in (float, int) or not -5 <= value <= 5 for value in table.values())
        ):
            raise ValueError("테이블 중심 좌표를 확인하세요.")
        horizontal, vertical = table["x"], table["y"]
        if min(width / 2 - abs(horizontal), height / 2 - abs(vertical)) < 1.3 - 1e-9:
            raise ValueError(f"{index + 1}번 테이블과 벽 사이에 0.8 m 이상 확보하세요.")
        if max(abs(horizontal), abs(vertical)) < 1:
            raise ValueError(f"{index + 1}번 테이블이 출발대와 너무 가깝습니다.")
        for previous in tables[:index]:
            if max(abs(horizontal - previous["x"]), abs(vertical - previous["y"])) < 1.8 - 1e-9:
                raise ValueError(f"{index + 1}번 테이블과 다른 테이블 사이에 0.8 m 이상 확보하세요.")
    return layout


def blocked(layout, start, end, margin=ROBOT_HALF_SIZE):
    """이동 선분 전체를 검사한다. 두 끝점이 모두 안전해도 중간에서 부딪힐 수 있다."""
    if not layout:
        return None
    for horizontal, vertical in (start, end):
        if (
            min(layout["width"] / 2 - abs(horizontal), layout["height"] / 2 - abs(vertical))
            < margin - 1e-9
        ):
            return "wall"
    half = TABLE_HALF_SIZE + margin - 1e-9
    for index, table in enumerate(layout["tables"], 1):
        # 선분의 시작은 0, 끝은 1이다. 두 축에서 테이블 안에 머무는 구간이 겹치면 충돌이다.
        enter, leave = 0.0, 1.0
        for axis, center in enumerate((table["x"], table["y"])):
            offset = center - start[axis]
            change = end[axis] - start[axis]
            if abs(change) < 1e-12:
                if abs(offset) > half:
                    break
            else:
                first, last = (offset - half) / change, (offset + half) / change
                enter = max(enter, min(first, last))
                leave = min(leave, max(first, last))
                if enter > leave:
                    break
        else:
            return f"table_{index}"
    return None


def serving_path(layout, target):
    """보이는 모서리끼리 연결한 그래프에서 다익스트라 알고리즘으로 최단 경로를 찾는다."""
    start = (0, 0)
    if blocked(layout, target, target, BUFFER):
        raise ValueError("벽 또는 테이블에서 0.32 m 이상 떨어진 지점을 선택하세요.")
    if not blocked(layout, start, target, BUFFER):
        return [start, target]
    # 테이블을 차체 반폭과 여유 거리만큼 넓혀서 로봇 중심의 경로로 계산한다.
    extent = TABLE_HALF_SIZE + BUFFER
    corners = [
        (table["x"] + horizontal, table["y"] + vertical)
        for table in layout["tables"]
        for horizontal in (-extent, extent)
        for vertical in (-extent, extent)
    ]
    pending = [(0, [start])]
    shortest = {start: 0}
    while pending:
        length, path = heapq.heappop(pending)
        current = path[-1]
        if current == target:
            return path
        if length > shortest[current]:
            continue
        for candidate in [target, *corners]:
            total = length + math.dist(current, candidate)
            if total >= shortest.get(candidate, math.inf) or blocked(layout, current, candidate, BUFFER):
                continue
            shortest[candidate] = total
            heapq.heappush(pending, (total, [*path, candidate]))
    raise ValueError("도달 가능한 통로가 없습니다.")


# 테이블 중심에서 0.9 m 떨어진 네 서비스 지점. 정차 후에는 손님을 향한다.
SERVICE_OFFSETS = {"left": (-0.9, 0), "right": (0.9, 0), "bottom": (0, -0.9), "top": (0, 0.9)}


def table_plan(layout, table_number, side):
    """기록 재검증 시에도 배치와 선택된 면으로 목표를 복원한다. 실제 도착점은 쓰지 않는다."""
    if type(table_number) is not int or not 1 <= table_number <= len(layout["tables"]):
        raise ValueError("선택한 테이블 번호가 배치에 없습니다.")
    if not isinstance(side, str) or side not in SERVICE_OFFSETS:
        raise ValueError("테이블의 정차 방향을 확인하세요.")
    table = layout["tables"][table_number - 1]
    horizontal, vertical = SERVICE_OFFSETS[side]
    target = (table["x"] + horizontal, table["y"] + vertical)
    path = serving_path(layout, target)
    # 폭 0.8 m 통로에서는 두 테이블의 정차 지점이 같다. 선택한 테이블로 방향을 정한다.
    return {
        "path": path,
        "length": sum(math.dist(path[index - 1], point) for index, point in enumerate(path) if index),
        "heading": math.degrees(math.atan2(-vertical, -horizontal)),
        "table_number": table_number,
        "service_side": side,
    }


def plan_for(parameters):
    """서빙은 자유롭게 우회하고, 동작 시험은 지정된 궤적을 그대로 검사한다."""
    layout = parameters.get("layout")
    scenario = parameters["scenario"]
    if scenario == "delivery":
        target = (parameters["target_x"], parameters["target_y"])
        path = serving_path(layout, target)
        length = sum(math.dist(path[index - 1], point) for index, point in enumerate(path) if index)
        previous = path[-2]
        heading = math.degrees(math.atan2(target[1] - previous[1], target[0] - previous[0]))
        # 테이블의 네 서비스 지점에서는 손님 쪽으로 정렬한다.
        # 폭 0.8 m 통로의 양쪽 테이블은 같은 정차 좌표를 공유한다.
        # 직접 클릭한 번호가 있으면 그 테이블만 바라본다. 좌표만 입력하면 기존 순서로 찾는다.
        selected = parameters.get("table_number")
        table_number = None
        for number, table in enumerate(layout["tables"], 1):
            if selected is not None and number != selected:
                continue
            horizontal, vertical = table["x"] - target[0], table["y"] - target[1]
            if (
                min(abs(horizontal), abs(vertical)) < 1e-7
                and abs(math.hypot(horizontal, vertical) - 0.9) < 1e-7
            ):
                heading = math.degrees(math.atan2(vertical, horizontal))
                table_number = number
                break
        if selected is not None and table_number is None:
            raise ValueError("목표 좌표가 선택한 테이블의 정차 지점과 다릅니다.")
        return {"path": path, "length": length, "heading": heading, "table_number": table_number}
    if layout:
        path = [(0, 0)]
        if scenario == "arc":
            radius = parameters["linear_speed"] / math.radians(parameters["angular_speed"])
            sweep = math.radians(parameters["arc_angle"])
            for step in range(1, 181):
                angle = abs(sweep) * step / 180
                path.append(
                    (radius * math.sin(angle), math.copysign(radius * (1 - math.cos(angle)), sweep))
                )
        elif scenario in ("forward", "backward", "route"):
            distance = parameters["distance"] * (-1 if scenario == "backward" else 1)
            path.extend([(distance, 0), (distance, parameters.get("target_y", 0))])
        if any(
            blocked(layout, path[index - 1], point, BUFFER) for index, point in enumerate(path) if index
        ):
            raise ValueError(
                "고정 경로가 벽이나 테이블에 가깝습니다. 목표를 변경하거나 서빙 주행을 선택하세요."
            )
    return {}
