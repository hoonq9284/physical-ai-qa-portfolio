"""브라우저와 터미널에서 보낸 조건을 똑같이 검사한다. 거리 단위는 미터, 각도는 도다."""

import json
import math
from pathlib import Path

from restaurant import check_layout

# 로컬에서는 웹 화면의 설정 파일을 읽고, 컨테이너에서는 빌드할 때 복사한 파일을 읽는다.
directory = Path(__file__).resolve().parent
source = directory / "scenarios.json"
if not source.exists():
    source = directory.parent / "pages" / "scenarios.json"
DEFINITIONS = json.loads(source.read_text(encoding="utf-8"))
SCENARIOS = DEFINITIONS["scenarios"]
FIELDS = DEFINITIONS["fields"]
STOPPING = DEFINITIONS["stopping"]
SPEED_TOLERANCE = DEFINITIONS["speed_tolerance"]


def parameters_for(request):
    """누락한 항목만 기본값으로 채운다. 무관한 옵션이나 범위 밖의 값은 조용히 고치지 않는다."""
    if not isinstance(request, dict):
        raise TypeError("주행 조건은 하나의 객체여야 합니다.")
    scenario = request.get("scenario", "route")
    if not isinstance(scenario, str) or scenario not in SCENARIOS:
        raise ValueError("지원하지 않는 시나리오입니다.")
    applicable = SCENARIOS[scenario]["fields"] + ["repetitions"]
    parameters = {"scenario": scenario}
    if scenario == "delivery" and "random_table" in request:
        if type(request["random_table"]) is not bool:
            raise ValueError("랜덤 주행은 참 또는 거짓으로 입력하세요.")
        if request["random_table"]:
            # 좌표는 회차별 경로에 기록한다. 사용자가 고정 좌표와 동시에 요청하면 거부한다.
            parameters["random_table"] = True
            applicable = [name for name in applicable if name not in ("target_x", "target_y")]
        else:
            request = {key: value for key, value in request.items() if key != "random_table"}
    if SCENARIOS[scenario].get("supports_obstacle"):
        obstacle = request.get("obstacle", False)
        if type(obstacle) is not bool:
            raise TypeError("장애물 유무는 참 또는 거짓으로 입력하세요.")
        parameters["obstacle"] = obstacle
        if obstacle:
            applicable.append("stop_signal_delay_milliseconds")
    if scenario == "delivery" or "layout" in request:
        parameters["layout"] = check_layout(request.get("layout", DEFINITIONS["layout"]))
    if parameters.get("random_table") and not parameters["layout"]["tables"]:
        raise ValueError("랜덤 주행에는 테이블이 1개 이상 필요합니다.")
    if scenario == "delivery" and not parameters.get("random_table") and "table_number" in request:
        number = request["table_number"]
        if type(number) is not int or not 1 <= number <= len(parameters["layout"]["tables"]):
            raise ValueError("선택한 테이블 번호가 배치에 없습니다.")
        parameters["table_number"] = number
    unknown = set(request).difference(applicable, parameters)
    if unknown:
        raise ValueError(f"{scenario}에서 사용할 수 없는 항목: {', '.join(sorted(unknown))}")

    for field in applicable:
        rules = {**FIELDS[field], **SCENARIOS[scenario].get("limits", {}).get(field, {})}
        value = request.get(field, rules["default"])
        # Python에서 True도 정수처럼 처리될 수 있어 자료형을 먼저 검사한다.
        if (
            type(value) not in (int, float)
            or not rules["min"] <= value <= rules["max"]
            or not math.isfinite(value)
            or (field == "repetitions" and type(value) is not int)
        ):
            raise ValueError(
                f"{rules['name']} 범위는 {rules['min']}~{rules['max']}{rules['unit']}입니다."
            )
        parameters[field] = value
    # 복합 주행의 X는 부호가 있는 좌표다. 어느 한 축만 이동해도 된다.
    if scenario == "route" and max(abs(parameters["distance"]), abs(parameters["target_y"])) < 0.5:
        raise ValueError("X 또는 Y 중 하나는 원점에서 0.5 m 이상 떨어져야 합니다.")
    if scenario == "arc":
        angle = abs(math.radians(parameters["arc_angle"]))
        radius = parameters["linear_speed"] / math.radians(parameters["angular_speed"])
        width = radius * math.sin(min(angle, math.pi / 2))
        height = radius * (1 - math.cos(angle))
        if radius * angle < 0.5 - 1e-9 or max(width, height) > 4 + 1e-9:
            raise ValueError("곡선은 길이 0.5 m 이상, 가로·세로 각각 4 m 이내로 설정하세요.")
    return parameters
