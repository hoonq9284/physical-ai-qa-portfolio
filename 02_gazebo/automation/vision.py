"""주황색 부품의 윗면에서 파지 목표를 정하고 인식과 제어 오차를 따로 측정한다."""
from math import atan2, degrees, dist, hypot

import numpy as np

from automation.assessment import ObservationError
from automation.depth_verification import PART_HEIGHT, POSITION_LIMIT, surface_pixels
from automation.plan import GraspTarget, INPUT_RANGES
from automation.rotation import ANGLE_LIMIT, FOCAL_LENGTH_PIXELS, direction_error, measure_surface_boxes
from services.depth_reference import BASE_HEIGHT
from services.point_cloud import base_coordinates


def estimate_surface(message, support_height=0):
    """입력 좌표나 Gazebo의 물체 자세를 참조하지 않고 실제 카메라 점군만 사용한다."""
    positions, valid, depths = base_coordinates(message)
    rows, columns, _ = surface_pixels(depths, FOCAL_LENGTH_PIXELS, FOCAL_LENGTH_PIXELS, support_height)
    # base_coordinates는 무효점을 제외한다. 같은 마스크로 윗면 픽셀 번호를 대응시킨다.
    selected = np.zeros_like(valid)
    selected[rows, columns] = True
    surface = measure_surface_boxes(positions[selected[valid]])
    if surface.yaw is None or abs(surface.length - 60) > 4 or abs(surface.width - 40) > 4:
        raise ObservationError("윗면 치수 또는 긴 변 방향 확인 필요")
    return surface


def camera_target(surface):
    """직사각형은 180° 대칭이다. 손목을 불필요하게 돌리지 않는 방향을 고른다."""
    x, y, top = map(float, surface.center)
    for value, key in ((x, "pick_x"), (y, "pick_y")):
        # 경계에 놓인 부품의 픽셀 오차만큼 여유를 둔다. 구역 밖 목표를 강제로 보정하지 않는다.
        lower, upper = INPUT_RANGES[key]
        if not lower - POSITION_LIMIT <= value <= upper + POSITION_LIMIT:
            raise ObservationError("카메라 측정 중심이 출발 구역 밖입니다")
    if surface.yaw is None or abs(top - PART_HEIGHT) > 2:
        raise ObservationError("수평 부품의 높이와 방향 확인 필요")
    yaw = surface.yaw if surface.yaw <= 90 else surface.yaw - 180
    # 카메라는 베이스 위의 윗면을 보고, 역기구학은 월드 기준 손가락 중점을 받는다.
    # 60mm 부품의 윗면보다 15mm 아래를 잡는다. 이때 손가락 하단은 상판 위 7.5mm다.
    return GraspTarget(x, y, BASE_HEIGHT + top - 15, yaw)


def assess_camera(message, surface, reference, grasp):
    """독립적인 Gazebo 자세와 비교한다. 기준값으로 카메라 추정이나 목표를 보정하지 않는다."""
    stamp = message.header.stamp
    x, y, z = reference.part
    actual_top = (x, y, z - BASE_HEIGHT + PART_HEIGHT / 2)
    position_error = dist(surface.center, actual_top)
    angle_error = direction_error(surface.yaw, reference.part_yaw)
    # 카메라 인식과 관절 제어가 모두 맞아도 중간에 잘못된 목표가 전달될 수 있다.
    target_angle_error = direction_error(grasp.yaw, surface.yaw)
    target_center = (grasp.x, grasp.y, grasp.height)
    expected_center = (*surface.center[:2], surface.center[2] + BASE_HEIGHT - 15)
    target_position_error = dist(target_center, expected_center)
    metrics = dict(camera_seconds=stamp.sec + stamp.nsec / 1e9, point_count=len(surface.points),
                   reference_top_mm=actual_top, reference_angle_deg=reference.part_yaw,
                   estimated_top_mm=tuple(map(float, surface.center)), estimated_angle_deg=surface.yaw,
                   position_error_mm=position_error, angle_error_deg=angle_error,
                   target_finger_center_mm=target_center, target_angle_deg=grasp.yaw,
                   target_angle_error_deg=target_angle_error, target_position_error_mm=target_position_error)
    if position_error > POSITION_LIMIT or angle_error > ANGLE_LIMIT:
        return metrics, "인식 오차 허용 범위 초과 (2mm, 3°)"
    if target_angle_error > 1e-6 or target_position_error > 1e-6:
        return metrics, "카메라 추정값과 파지 목표 불일치"
    return metrics, None


def assess_gripper(frame, grasp, metrics):
    """닫기 직전에 양쪽 손가락의 실제 위치를 측정한다. 관절 명령값으로 대체하지 않는다."""
    horizontal = frame.right[0] - frame.left[0]
    lateral = frame.right[1] - frame.left[1]
    if hypot(horizontal, lateral) < 1:
        raise ObservationError("손가락 방향 측정 불가")
    # 기준 자세에서 왼쪽 → 오른쪽 손가락은 +Y축이다. 수직인 긴 변의 방향으로 환산한다.
    measured = degrees(atan2(-horizontal, lateral))
    angle_error = direction_error(measured, grasp.yaw)
    position_error = dist(frame.center, (grasp.x, grasp.y, grasp.height))
    metrics.update(actual_finger_center_mm=frame.center, actual_angle_deg=measured,
                   control_position_error_mm=position_error, control_angle_error_deg=angle_error)
    if position_error > 1 or angle_error > 1:
        return "하강 후 그리퍼 중심 또는 방향 오차 초과 (1mm, 1°)"
    return None
