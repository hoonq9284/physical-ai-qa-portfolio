"""점군으로 찾은 파지 위치에서 펜스를 넘어가는 세 이송 높이를 비교하고 실행 궤적을 만든다."""
from math import degrees, dist, isfinite, radians

import planning_context
from builtin_interfaces.msg import Duration
from moveit.core.collision_detection import CollisionRequest
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

from automation.assessment import ObservationError
from automation.path_check import (
    FENCE_CENTER_X, FENCE_CENTER_Y, FENCE_LENGTH, FENCE_THICKNESS, HEIGHT_INCREASES,
    INTERVALS, PART_HEIGHT, PART_WIDTH, TABLE_HEIGHT, collision_at, planning_scene,
)
from automation.plan import HEIGHT_MARGIN, TRAVEL_CENTER, sequence
from services.joints import HOME, JOINT_NAMES, LIMITS


def fence_description(height):
    """충돌 모델은 계획과 동일한 위치에 두되 Gazebo에는 여유 높이를 더하지 않는다."""
    size = f"{FENCE_LENGTH/1000} {FENCE_THICKNESS/1000} {height/1000}"
    geometry = f"<geometry><box><size>{size}</size></box></geometry>"
    return f"""<sdf version="1.9"><model name="transfer_fence">
      <static>true</static>
      <pose>{FENCE_CENTER_X/1000} {FENCE_CENTER_Y/1000} {(TABLE_HEIGHT+height/2)/1000} 0 0 0</pose>
      <link name="panel">
        <collision name="barrier">{geometry}</collision>
        <visual name="barrier_surface">{geometry}
          <material><ambient>1 0.66 0.08 1</ambient><diffuse>1 0.66 0.08 1</diffuse></material>
        </visual>
      </link></model></sdf>"""


def joint_positions(target):
    # 물리적으로 부품에 닿은 손가락은 닫힘 명령 폭까지 내려가지 않는다.
    width = max(PART_WIDTH, target[6])
    return dict(zip(JOINT_NAMES, [*map(radians, target[:6]), width/2000, width/2000]))


def interpolate(start, end, fraction):
    return tuple(a + fraction * (b - a) for a, b in zip(start, end))


def blocked_stage(steps, robot, loaded, request):
    """파지 전과 해제 후에는 빈 손으로, 상승·이송·배치는 부품을 붙여 검사한다."""
    start = HOME
    for stage, end, _ in steps:
        scene = loaded if stage in ("상승", "이송", "배치") else robot
        for index in range(INTERVALS + 1):
            target = interpolate(start, end, index / INTERVALS)
            if collision_at(scene, joint_positions(target), request):
                return stage
        start = end
    return None


def timed_path(waypoints, start, end):
    """계획기가 반환한 관절 경로를 초반과 끝에서 느려지는 시간 간격으로 보간한다."""
    if len(waypoints) < 2 or any(len(point) != 6 or not all(map(isfinite, point)) for point in waypoints):
        raise ObservationError("계획 경로의 관절값 누락 또는 오류")
    angles = [tuple(map(degrees, point)) for point in waypoints]
    if dist(angles[0], start[:6]) > 0.01 or dist(angles[-1], end[:6]) > 0.01:
        raise ObservationError("계획 경로의 시작 또는 도착 관절값 불일치")
    # 이번 실습은 수직 파지로 높이를 바꾸는 경로만 허용한다. 다른 형태의 우회는 실행하지 않는다.
    for index, point in enumerate(angles):
        expected = interpolate(start[:6], end[:6], index / (len(angles) - 1))
        if dist(point, expected) > 0.1:
            raise ObservationError("수직 파지 이송 범위 밖의 계획 경로")
    path = []
    for index in range(INTERVALS + 1):
        fraction = index / INTERVALS
        progress = fraction**3 * (10 - 15 * fraction + 6 * fraction**2)
        position = progress * (len(angles) - 1)
        segment = min(int(position), len(angles) - 2)
        joints = interpolate(angles[segment], angles[segment+1], position-segment)
        if any(not low <= value <= high for value, (low, high) in zip(joints, LIMITS)):
            raise ObservationError("계획 경로가 관절 제한 초과")
        path.append((*joints, end[6]))
    return path


def plan_cycle(settings, grasp, planning):
    """단순 화면의 선택값을 신뢰하지 않고 실측 파지 위치와 각도로 전체 작업을 다시 검사한다."""
    height = settings.fence_height + HEIGHT_MARGIN
    robot = planning_scene(height, False)
    loaded = planning_scene(height, True)
    request = CollisionRequest()
    planning.update(fence_height_mm=settings.fence_height, height_margin_mm=HEIGHT_MARGIN,
                    candidates=[], selected_increase_mm=None)
    for increase in HEIGHT_INCREASES:
        steps = sequence(settings, grasp, TRAVEL_CENTER + increase)
        blocked = blocked_stage(steps, robot, loaded, request)
        planning["candidates"].append(dict(increase_mm=increase, blocked_stage=blocked))
        if blocked:
            continue

        # 상승 완료 자세에서 시작한다. 계획기의 해가 없을 때 기존 단일 목표 명령으로 대체하지 않는다.
        targets = {stage: target for stage, target, _ in steps}
        start, end = targets["상승"], targets["이송"]
        if collision_at(loaded, joint_positions(start), request):
            raise ObservationError("이송 시작 자세 충돌")
        waypoints = planning_context.plan_transfer(loaded, list(map(radians, end[:6])))
        path = timed_path(waypoints, start, end)
        if any(collision_at(loaded, joint_positions(point), request) for point in path):
            planning["candidates"][-1]["blocked_stage"] = "이송 궤적"
            continue
        planning.update(selected_increase_mm=increase, planner="RRTConnect",
                        waypoint_count=len(waypoints), command_points=len(path))
        return steps, path
    return None


def transfer_command(current, path, target, seconds):
    """명령 직전 실제 관절과 파지 폭을 확인하고 검사한 경로 전체를 한 번에 전달한다."""
    if (not all(map(isfinite, current)) or len(path) != INTERVALS + 1 or dist(current[:6], path[0][:6]) > 0.5
            or abs(current[6] - PART_WIDTH) > 1 or dist(path[-1], target) > 0.01):
        raise ObservationError("현재 관절 또는 목표값과 계획 경로 불일치")
    command = JointTrajectory(joint_names=list(JOINT_NAMES))
    for index, point in enumerate(path):
        elapsed = round(seconds * 1e9 * index / INTERVALS)
        whole, remainder = divmod(elapsed, 1_000_000_000)
        # 제어기에는 실제 파지 폭 40mm 대신 원래의 닫힘 명령을 계속 주어 파지를 유지한다.
        positions = [*map(radians, point[:6]), point[6]/2000, point[6]/2000]
        command.points.append(JointTrajectoryPoint(
            positions=positions, time_from_start=Duration(sec=whole, nanosec=remainder)))
    return command


def check_crossing(samples, planning):
    """펜스 중심선을 지날 때 Gazebo가 관측한 부품 밑면과 실제 펜스의 수직 차이를 기록한다."""
    crossing = [frame for frame in samples if abs(frame.part[1] - FENCE_CENTER_Y) <= FENCE_THICKNESS / 2
                and abs(frame.part[0] - FENCE_CENTER_X) <= FENCE_LENGTH / 2]
    if not crossing or any(frame.part_yaw is None for frame in crossing):
        raise ObservationError("펜스 위 수평 부품의 통과 표본 확인 불가")
    minimum = min(frame.part[2] for frame in crossing) - PART_HEIGHT / 2
    clearance = minimum - TABLE_HEIGHT - planning["fence_height_mm"]
    planning.update(crossing_samples=len(crossing), measured_clearance_mm=clearance)
    if clearance <= 0:
        return "펜스 통과 시 부품의 수직 여유 없음"
    return None
