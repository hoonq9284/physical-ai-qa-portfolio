"""작업대에 수직으로 접근하는 UR5e의 관절 목표를 계산한다. 입력 단위는 mm다."""
from dataclasses import dataclass
from math import acos, atan2, degrees, hypot, pi, sin, cos, sqrt

from services.joints import HOME, LIMITS


@dataclass(frozen=True)
class Settings:
    pick_x: int = 492
    pick_y: int = 133
    place_x: int = 520
    place_y: int = -170
    grip_width: int = 36
    repeats: int = 1
    transfer_seconds: float = 3.4
    mass_grams: int = 200
    friction_coefficient: float = 1.0
    vision_guided: bool = False
    part_angle: int = 0
    fence_height: int = 0  # 0은 펜스를 사용하지 않는 일반 이송이다.
    conveyor_speed: int = 0  # 벨트의 이동 속력(mm/s). 0이면 정지 부품 실습이다.
    grip_delay_ms: int = 0  # 시간 오차의 영향을 재현하려고 닫힘 명령에 추가하는 지연이다.
    grip_compensation_ms: int = 0  # 지연을 예상하고 파지 요청을 앞당기는 시간이다.

    @property
    def minimum_static_force_newtons(self):
        """정지한 부품 양쪽에 필요한 수직항력의 합(N). 시뮬레이터의 힘 측정값은 아니다."""
        return self.mass_grams / 1000 * 9.81 / self.friction_coefficient

    def __post_init__(self):
        if type(self.vision_guided) is not bool:
            raise ValueError("비전 기반 파지 사용 여부를 확인하세요")
        if self.part_angle and not self.vision_guided:
            raise ValueError("부품 회전은 비전 기반 파지 모드에서만 사용합니다")
        if type(self.fence_height) is not int or (self.fence_height and not
                FENCE_LIMITS[0] <= self.fence_height <= FENCE_LIMITS[1]):
            raise ValueError("펜스 높이는 0 또는 100~320mm입니다")
        if self.fence_height and not self.vision_guided:
            raise ValueError("펜스 이송에는 비전 기반 파지가 필요합니다")
        if type(self.conveyor_speed) is not int or (self.conveyor_speed and not
                CONVEYOR_SPEED_LIMITS[0] <= self.conveyor_speed <= CONVEYOR_SPEED_LIMITS[1]):
            raise ValueError("컨베이어 속력은 0 또는 10~20mm/s입니다")
        # 과보상 조건도 시험할 수 있도록 지연과 보상을 독립적으로 검증한다.
        for label, value in (("파지 지연", self.grip_delay_ms), ("지연 보상", self.grip_compensation_ms)):
            if type(value) is not int or not GRIP_TIMING_LIMITS[0] <= value <= GRIP_TIMING_LIMITS[1]:
                raise ValueError(f"{label} 값은 0~500ms 정수로 입력하세요")
            if value and not self.conveyor_speed:
                raise ValueError(f"{label} 설정은 컨베이어 실습 전용입니다")
        if self.conveyor_speed and (self.vision_guided or self.grip_width != 36):
            raise ValueError("컨베이어는 자체 카메라 추적과 닫힘 목표 36mm를 사용합니다")
        for key, (low, high) in INPUT_RANGES.items():
            value = getattr(self, key)
            allowed = (int, float) if key in DECIMAL_FIELDS else (int,)
            if type(value) not in allowed or not low <= value <= high:
                raise ValueError(f"{key} 허용 범위 {low}~{high}")
            if key in DECIMAL_FIELDS and round(value, DECIMAL_FIELDS[key]) != value:
                raise ValueError(f"{key} 소수점 {DECIMAL_FIELDS[key]}자리까지 입력")


# 접근과 복귀에 여유가 있는 두 구역으로 제한한다. 자유 공간의 충돌 검사는 수행하지 않는다.
DECIMAL_FIELDS = {"transfer_seconds": 1, "friction_coefficient": 2}
INPUT_RANGES = dict(pick_x=(490, 520), pick_y=(100, 220),
                    place_x=(490, 520), place_y=(-220, -100),
                    grip_width=(30, 60), repeats=(1, 10), transfer_seconds=(0.5, 5.0),
                    mass_grams=(50, 1000), friction_coefficient=(0.01, 1.0), part_angle=(0, 360))
PART_CENTER = 780  # 상판 750 + 부품 높이의 절반 30
GRASP_CENTER = 795  # 손가락 하단이 작업대에서 7.5mm 떨어진다.
TRAVEL_CENTER = 980
FENCE_LIMITS = (100, 320)
CONVEYOR_SPEED_LIMITS = (10, 20)
GRIP_TIMING_LIMITS = (0, 500)
HEIGHT_MARGIN = 10  # 이송 실습에서 계획에만 추가하는 펜스 여유 높이(mm)


@dataclass(frozen=True)
class GraspTarget:
    """양쪽 손가락의 중점(월드 mm)과 그리퍼의 수직축 회전각(도)."""
    x: float
    y: float
    height: float
    yaw: float


def vertical_pose(x, y, height, width, yaw=0):
    """제조사 UR5e 치수 및 우리 그리퍼의 손가락 중심을 기준으로 한 제한적 역기구학."""
    # 손목의 측면 오프셋을 제외한 뒤, 어깨와 팔꿈치가 움직이는 평면으로 투영한다.
    upper_arm, forearm = 425.0, 392.2
    lateral_offset = 133.3
    radius = hypot(x, y)
    if radius <= lateral_offset:
        raise ValueError("베이스에 너무 가깝습니다.")
    reach = sqrt(radius**2 - lateral_offset**2)
    base = atan2(y, x) - atan2(lateral_offset, reach)
    horizontal = reach - 99.7
    vertical = (750 + 162.5 - 99.6 - 87.5) - height

    # 코사인 법칙으로 팔꿈치 각을 구한다. 이 작업대에서는 팔꿈치가 위에 있는 해를 쓴다.
    cosine = (horizontal**2 + vertical**2 - upper_arm**2 - forearm**2) / (2 * upper_arm * forearm)
    if not -1 <= cosine <= 1:
        raise ValueError("작업 가능 영역 밖입니다.")
    elbow = acos(cosine)
    shoulder = atan2(vertical, horizontal) - atan2(forearm * sin(elbow), upper_arm + forearm * cosine)
    # 수직 접근 자세에서 손목 3의 축은 아래를 향한다. 베이스 회전을 상쇄한 뒤
    # 원하는 그리퍼 회전각을 빼야 위에서 본 양의 방향(반시계)으로 회전한다.
    angles = (base, shoulder, elbow, -pi/2 - shoulder - elbow, -pi/2)
    goal = (*map(degrees, angles), degrees(base) - yaw, width)
    if any(not low <= value <= high for value, (low, high) in zip(goal, LIMITS)):
        raise ValueError("수동 실습 관절 범위 밖입니다.")
    return goal


def sequence(settings, grasp=None, travel_height=TRAVEL_CENTER):
    """단계별 목표와 소요 시간(초). 실제 도달과 부품 이동은 별도 관측으로 검증한다."""
    if grasp is None:
        if settings.vision_guided or settings.conveyor_speed:
            raise ValueError("카메라 측정 없이 비전 기반 파지를 실행할 수 없습니다")
        grasp = GraspTarget(settings.pick_x, settings.pick_y, GRASP_CENTER, 0)
    source = (grasp.x, grasp.y)
    destination = (settings.place_x, settings.place_y)
    width = settings.grip_width
    return [
        ("접근", vertical_pose(*source, TRAVEL_CENTER, 68, grasp.yaw), 1.8),
        ("하강", vertical_pose(*source, grasp.height, 68, grasp.yaw), 1.6),
        ("파지", vertical_pose(*source, grasp.height, width, grasp.yaw), 1.1),
        ("상승", vertical_pose(*source, travel_height, width, grasp.yaw), 1.6),
        ("이송", vertical_pose(*destination, travel_height, width, grasp.yaw), settings.transfer_seconds),
        # 작업대에 강제로 누르지 않도록 3mm 위에서 멈추고 폭을 연다.
        ("배치", vertical_pose(*destination, GRASP_CENTER + 3, width, grasp.yaw), 1.6),
        ("해제", vertical_pose(*destination, GRASP_CENTER + 3, 68, grasp.yaw), 1.1),
        ("후퇴", vertical_pose(*destination, travel_height, 80, grasp.yaw), 1.6),
        ("복귀", HOME, 1.9),
    ]
