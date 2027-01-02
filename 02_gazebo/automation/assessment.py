"""관측 단계별 판정. 화면에서 반올림한 수치나 제어기의 목표값을 사용하지 않는다."""
from dataclasses import dataclass
from math import dist, isfinite

from automation.plan import PART_CENTER
from services.joints import HOME


@dataclass(frozen=True)
class Frame:
    seconds: float
    part: tuple
    left: tuple
    right: tuple
    part_yaw: float | None = None

    @property
    def center(self):
        return tuple((a + b) / 2 for a, b in zip(self.left, self.right))

    @property
    def gap(self):
        # 양 손가락 중심 거리에서 두께의 절반씩(6 + 6mm)을 뺀다.
        return dist(self.left, self.right) - 12


class ObservationError(Exception):
    """관측이 끊긴 시험은 성공 또는 제품 결함으로 단정할 수 없다."""


def check_samples(samples):
    if len(samples) < 2:
        raise ObservationError("부품 위치 표본 부족")
    for sample in samples:
        if not all(map(isfinite, (*sample.part, *sample.left, *sample.right, sample.seconds))):
            raise ObservationError("유효하지 않은 위치")
    for previous, current in zip(samples, samples[1:]):
        if not 0 < round((current.seconds - previous.seconds) * 1e9) <= 200_000_000:
            raise ObservationError("부품 관측 시간 역전 또는 200ms 초과 공백")


def check_motion(stage, samples, settings, initial_height, metrics):
    """실패 시 원인을 반환한다. 잡은 상태에서는 손가락과 물체의 상대 위치도 감시한다."""
    check_samples(samples)
    last = samples[-1]
    if stage in ("접근", "하강"):
        origin = (settings.pick_x, settings.pick_y, PART_CENTER)
        peak = max(dist(frame.part, origin) for frame in samples)
        metrics["max_pick_error_mm"] = max(metrics.get("max_pick_error_mm", 0), peak)
        if peak > 1:
            return "출발 위치 이탈 1mm 초과"
    if stage == "파지":
        metrics["gap_mm"] = last.gap
        # 닫힘 명령은 40mm보다 작아도 실물 폭 40mm에 막혀야 한다.
        if abs(last.gap - 40) > 1 or dist(last.center[:2], last.part[:2]) > 3:
            return "파지 폭 또는 중심 불일치"
        # 명령 폭에 그대로 도달했다면 부품에 막혔다고 볼 수 없다. 실제 지지는 상승에서 확인한다.
        if settings.grip_width >= 40 or last.gap <= settings.grip_width + 0.2:
            return "파지 접촉 근거 부족"
    if stage == "상승":
        metrics["lift_mm"] = last.part[2] - initial_height
        if metrics["lift_mm"] < 175:
            return "부품 상승 부족"
    if stage in ("상승", "이송", "배치"):
        # 종료 시점만 검사하면 도중에 떨어졌다가 다른 위치에 닿은 경우를 놓칠 수 있다.
        separation = max(dist(frame.part, (*frame.center[:2], frame.center[2] - 15))
                         for frame in samples)
        metrics["max_slip_mm"] = max(metrics.get("max_slip_mm", 0), separation)
        if stage == "이송":
            # 부품 중심과 그리퍼 기준점의 3차원 거리다. 회차 전체 최댓값과 구분한다.
            metrics["transfer_peak_offset_mm"] = separation
            metrics["minimum_lift_mm"] = min(frame.part[2] for frame in samples) - initial_height
            if metrics["minimum_lift_mm"] < 170:
                return "이송 중 높이 이탈"
        if separation > 8:
            return "부품 이탈 또는 미끄러짐"
    if stage in ("해제", "후퇴", "복귀"):
        target = (settings.place_x, settings.place_y, PART_CENTER)
        metrics["final_position_mm"] = last.part
        metrics["error_mm"] = dist(last.part, target)
        if metrics["error_mm"] > 5:
            return "배치 오차 5mm 초과"
        peak = max(dist(frame.part, target) for frame in samples)
        metrics["max_place_error_mm"] = max(metrics.get("max_place_error_mm", 0), peak)
        if peak > 5:
            return "동작 중 부품 위치 이탈 5mm 초과"
    return None


def check_joints(stage, current, target, metrics):
    """각 관절 오차를 별도로 비교한다. 접촉으로 폭이 제한되는 구간은 실제 부품으로 판정한다."""
    angle_error = max(abs(a - b) for a, b in zip(current[:6], target[:6]))
    if stage == "복귀":
        metrics["home_error_deg"] = angle_error
        metrics["home_width_error_mm"] = abs(current[6] - HOME[6])
    if angle_error > 0.2:
        return "관절 각도 오차 0.2° 초과"
    if stage not in ("파지", "상승", "이송", "배치") and abs(current[6] - target[6]) > 0.2:
        return "그리퍼 폭 오차 0.2mm 초과"
    return None
