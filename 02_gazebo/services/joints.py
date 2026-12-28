"""로봇이 보내는 관절 상태와 사람이 지정한 목표 자세 사이의 단위 변환."""
import math

from builtin_interfaces.msg import Duration
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

# /joint_states 배열의 수신 순서는 제어기의 관절 순서와 다를 수 있다.
# 이름을 이용해 여섯 회전 관절과 두 직선 관절을 항상 같은 순서로 읽는다.
ARM_JOINTS = (
    "shoulder_pan_joint", "shoulder_lift_joint", "elbow_joint",
    "wrist_1_joint", "wrist_2_joint", "wrist_3_joint",
)
JOINT_NAMES = (*ARM_JOINTS, "left_slide", "right_slide")
HOME = (0, -90, 90, -90, -90, 0, 80)
# 수동 실습 입력 범위이다. 실제 로봇의 최대 범위나 충돌 회피를 보장하는 값은 아니다.
LIMITS = ((-90, 90), (-120, -60), (55, 125), (-150, -30), (-150, -30), (-180, 180), (0, 80))


def read_positions(message):
    """ROS 단위(rad, m)를 화면 단위(도, mm)로 바꾼다. 불완전한 표본은 표시하지 않는다."""
    if len(message.name) != len(message.position) or len(set(message.name)) != len(message.name):
        return None
    positions = dict(zip(message.name, message.position))
    if not all(name in positions and math.isfinite(positions[name]) for name in JOINT_NAMES):
        return None
    angles = [math.degrees(positions[name]) for name in ARM_JOINTS]
    width = (positions["left_slide"] + positions["right_slide"]) * 1000
    return (*angles, width)


def make_trajectory(current, target):
    """모든 축이 같은 시각에 도착하도록 목표점 하나와 이동 시간을 지정한다."""
    if len(target) != len(LIMITS) or any(
        not lower <= value <= upper for value, (lower, upper) in zip(target, LIMITS)
    ):
        raise ValueError("수동 실습 범위를 벗어난 목표값입니다.")

    # 폭 60mm를 요청하면 각 손가락은 중심에서 30mm씩 벌어진다.
    finger_position = target[-1] / 2000
    point = JointTrajectoryPoint()
    point.positions = [math.radians(value) for value in target[:6]] + [finger_position] * 2

    # 위치만 주면 제어기는 직선 보간한다. 팔은 초당 30도, 양손가락 폭은 초당 40mm 기준이다.
    angle_change = max(abs(goal - start) for goal, start in zip(target[:6], current[:6]))
    seconds = max(1, angle_change / 30, abs(target[-1] - current[-1]) / 40)
    point.time_from_start = Duration(sec=math.ceil(seconds))
    return JointTrajectory(joint_names=list(JOINT_NAMES), points=[point])


def validate_manual(command):
    """화면 외부에서 전송된 수동 명령도 같은 관절 순서와 범위로 제한한다."""
    if tuple(command.joint_names) != JOINT_NAMES or len(command.points) != 1:
        raise ValueError("관절 순서 또는 목표점 개수 오류")
    point = command.points[0]
    if (len(point.positions) != len(JOINT_NAMES) or point.velocities or point.accelerations
            or point.effort or command.header.stamp.sec or command.header.stamp.nanosec):
        raise ValueError("즉시 실행할 위치 목표 한 개만 허용")
    for position, (lower, upper) in zip(point.positions[:6], LIMITS):
        if not math.radians(lower) <= position <= math.radians(upper):
            raise ValueError("관절 각도 범위 초과")
    left, right = point.positions[-2:]
    if left != right or not 0 <= left <= LIMITS[-1][1] / 2000:
        raise ValueError("손가락 위치 오류")
    duration = point.time_from_start
    if not 1 <= duration.sec <= 12 or duration.nanosec:
        raise ValueError("이동 시간은 1~12초 정수만 허용")
    return duration.sec
