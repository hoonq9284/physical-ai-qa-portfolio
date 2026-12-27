"""명령 정책만 모아 둔다. ROS 2 없이도 시간 경계와 부호를 시험할 수 있다."""

import math

# 선속도는 초당 미터, 각속도는 초당 라디안이다. 양의 각속도는 좌회전이다.
# 각 쌍의 첫 숫자는 전진, 두 번째는 회전이다. 예를 들어 (0, π/2)는 제자리에서 초당 90° 좌회전한다.
VELOCITIES = {
    "forward": (1.0, 0.0),
    "backward": (-1.0, 0.0),
    "turn-left": (0.0, math.pi / 2),
    "turn-right": (0.0, -math.pi / 2),
    "stop": (0.0, 0.0),
}
# 수동 주행은 고정 속도다. 110밀리초마다 새 명령이 오므로 350밀리초가 지나면 정지한다.
ALLOWED_COMMANDS = {*VELOCITIES, "reset", "run"}
MANUAL_COMMAND_LIFETIME_SECONDS = 0.35


def motion_schedule(parameters):
    """동작별 종료 시각을 계산한다. 측정 결과로 목표 지점을 보정하지 않는 시간 기반 제어다."""
    scenario = parameters["scenario"]
    segments = []
    if scenario == "arc":
        segments.append((abs(parameters["arc_angle"]) / parameters["angular_speed"], "arc"))
    if scenario in ("forward", "backward", "route"):
        duration = abs(parameters["distance"]) / parameters["linear_speed"]
        reverse = scenario == "backward" or parameters["distance"] < 0
        if duration:
            segments.append((duration, "backward" if reverse else "forward"))
    if scenario in ("left", "right"):
        duration = parameters["angle"] / parameters["angular_speed"]
        segments.append((duration, "turn-right" if scenario == "right" else "turn-left"))
    if scenario == "route" and parameters["target_y"] != 0:
        # 출발점에서 +X를 바라본다. Y의 부호는 회전 방향을, 절댓값은 두 번째 이동 거리를 정한다.
        turn = "turn-left" if parameters["target_y"] > 0 else "turn-right"
        segments.append((90 / parameters["angular_speed"], turn))
        segments.append((abs(parameters["target_y"]) / parameters["linear_speed"], "forward"))
    segments.append((1.0 if scenario == "stop" else 0.5, "stop"))

    elapsed = 0.0
    schedule = []
    for duration, command in segments:
        elapsed += duration
        schedule.append((elapsed, command))
    return schedule


def planned_command(elapsed_seconds, schedule):
    # 정확히 경계에 도달하면 다음 명령으로 넘어간다.
    for end_seconds, command in schedule:
        if elapsed_seconds < end_seconds:
            return command
    return "stop"


def command_velocity(command, parameters=None):
    """속력은 양수로 입력받고, 방향에 맞춰 부호를 붙여 ROS 2 단위로 변환한다."""
    # 곡선에서는 하나의 속도 메시지에 전진과 좌회전을 함께 실어 보낸다.
    if command == "arc":
        return float(parameters["linear_speed"]), math.copysign(
            math.radians(parameters["angular_speed"]), parameters["arc_angle"]
        )
    forward, rotation = VELOCITIES[command]
    if parameters is None:
        return forward, rotation
    linear_speed = forward * parameters.get("linear_speed", 0)
    angular_speed = math.radians(parameters.get("angular_speed", 0))
    return linear_speed, math.copysign(angular_speed, rotation) if rotation else 0.0
