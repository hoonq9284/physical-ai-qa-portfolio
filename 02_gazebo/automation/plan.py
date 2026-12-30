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

    @property
    def minimum_static_force_newtons(self):
        """정지한 부품 양쪽에 필요한 수직항력의 합(N). 시뮬레이터의 힘 측정값은 아니다."""
        return self.mass_grams / 1000 * 9.81 / self.friction_coefficient

    def __post_init__(self):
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
                    mass_grams=(50, 1000), friction_coefficient=(0.01, 1.0))
PART_CENTER = 780  # 상판 750 + 부품 높이의 절반 30
GRASP_CENTER = 795  # 손가락 하단이 작업대에서 7.5mm 떨어진다.
TRAVEL_CENTER = 980


def vertical_pose(x, y, height, width):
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
    # 베이스가 회전한 만큼 마지막 손목을 돌리면 두 손가락은 계속 Y 방향으로 벌어진다.
    angles = (base, shoulder, elbow, -pi/2 - shoulder - elbow, -pi/2, base)
    goal = (*map(degrees, angles), width)
    if any(not low <= value <= high for value, (low, high) in zip(goal, LIMITS)):
        raise ValueError("수동 실습 관절 범위 밖입니다.")
    return goal


def sequence(settings):
    """단계별 목표와 소요 시간(초). 실제 도달과 부품 이동은 별도 관측으로 검증한다."""
    source = (settings.pick_x, settings.pick_y)
    destination = (settings.place_x, settings.place_y)
    width = settings.grip_width
    return [
        ("접근", vertical_pose(*source, TRAVEL_CENTER, 68), 1.8),
        ("하강", vertical_pose(*source, GRASP_CENTER, 68), 1.6),
        ("파지", vertical_pose(*source, GRASP_CENTER, width), 1.1),
        ("상승", vertical_pose(*source, TRAVEL_CENTER, width), 1.6),
        ("이송", vertical_pose(*destination, TRAVEL_CENTER, width), settings.transfer_seconds),
        # 작업대에 강제로 누르지 않도록 3mm 위에서 멈추고 폭을 연다.
        ("배치", vertical_pose(*destination, GRASP_CENTER + 3, width), 1.6),
        ("해제", vertical_pose(*destination, GRASP_CENTER + 3, 68), 1.1),
        ("후퇴", vertical_pose(*destination, TRAVEL_CENTER, 80), 1.6),
        ("복귀", HOME, 1.9),
    ]
