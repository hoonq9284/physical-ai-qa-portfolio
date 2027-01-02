"""고정된 상부 카메라로 작업대 위 부품 윗면의 중심을 측정한다. 길이 단위는 mm다."""
from dataclasses import dataclass
from math import dist, isfinite

import numpy as np


CAMERA_IN_BASE = (640, -60, 900)
PART_HEIGHT = 60
POSITION_LIMIT = 2.0


class MeasurementUnavailable(ValueError):
    """신뢰할 수 있는 측정 쌍이 없을 때는 위치 오차 판정을 보류한다."""


@dataclass(frozen=True)
class Measurement:
    # 경계는 양 끝 픽셀을 포함하는 0부터 시작하는 번호다.
    bounds: tuple
    camera: tuple
    base: tuple

    @property
    def center(self):
        left, top, right, bottom = self.bounds
        return (left + right) / 2, (top + bottom) / 2


def connected_regions(mask):
    """상하좌우가 이어진 픽셀만 한 물체로 묶어 서로 다른 물체 사이를 중심으로 잡지 않는다."""
    remaining = set(zip(*np.nonzero(mask)))
    while remaining:
        pending = [remaining.pop()]
        region = []
        while pending:
            row, column = pending.pop()
            region.append((row, column))
            for neighbor in ((row-1, column), (row+1, column), (row, column-1), (row, column+1)):
                if neighbor in remaining:
                    remaining.remove(neighbor)
                    pending.append(neighbor)
        yield region


def measure_surface(depths, intrinsics):
    """기준 좌표를 보지 않고 깊이와 카메라 내부 파라미터만으로 윗면 중심을 추정한다."""
    if depths.shape != (240, 320) or len(intrinsics) != 9:
        raise MeasurementUnavailable("카메라 해상도와 설정 확인 필요")
    horizontal_focal, vertical_focal = intrinsics[0], intrinsics[4]
    principal_column, principal_row = intrinsics[2], intrinsics[5]
    if (not all(isfinite(value) for value in intrinsics)
            or min(horizontal_focal, vertical_focal) <= 0):
        raise MeasurementUnavailable("카메라 초점거리 확인 필요")

    rows, columns, bounds = surface_pixels(depths, horizontal_focal, vertical_focal)
    left, top, right, bottom = bounds
    # Gazebo가 내보내는 광선은 픽셀 칸의 중심을 지난다. 0번 칸의 중심은 0.5이다.
    column = (left + right) / 2 + 0.5
    row = (top + bottom) / 2 + 0.5
    depth = float(np.median(depths[rows, columns]))
    camera_x = (column - principal_column) * depth / horizontal_focal
    camera_y = (row - principal_row) * depth / vertical_focal
    # 이 카메라의 광학 좌표축은 베이스 기준으로 각각 -Y, -X, -Z 방향이다.
    base = (CAMERA_IN_BASE[0] - camera_y, CAMERA_IN_BASE[1] - camera_x,
            CAMERA_IN_BASE[2] - depth)
    return Measurement(bounds, (camera_x, camera_y, depth), base)


def surface_pixels(depths, horizontal_focal, vertical_focal, support_height=0):
    """깊이 영상과 파지용 점군이 동일한 60 × 40 × 60mm 부품 윗면을 선택한다."""
    expected_depth = CAMERA_IN_BASE[2] - PART_HEIGHT - support_height
    expected_area = 60 * 40 * horizontal_focal * vertical_focal / expected_depth**2
    mask = np.abs(depths - expected_depth) <= 2
    if not mask.any():
        raise MeasurementUnavailable("작업대 위 부품을 찾지 못했습니다")
    if mask.sum() > 4 * expected_area:
        raise MeasurementUnavailable("깊이 영역이 너무 넓습니다")
    candidates = [region for region in connected_regions(mask)
                  if 0.90 * expected_area <= len(region) <= 1.10 * expected_area]
    if len(candidates) != 1:
        raise MeasurementUnavailable("부품 크기·가림·후보 수 확인 필요")
    rows, columns = np.array(candidates[0]).T
    left, top, right, bottom = map(int, (columns.min(), rows.min(), columns.max(), rows.max()))
    if left == 0 or top == 0 or right == depths.shape[1]-1 or bottom == depths.shape[0]-1:
        raise MeasurementUnavailable("부품이 화면 가장자리에 있습니다")
    # 부품 바로 옆에 더 가까운 물체나 무효값이 있으면 가려진 중심을 정답으로 취급하지 않는다.
    neighborhood = depths[top-1:bottom+2, left-1:right+2]
    if not np.isfinite(neighborhood).all() or neighborhood.min() < expected_depth - 2:
        raise MeasurementUnavailable("부품 주변 가림 또는 깊이 누락")

    return rows, columns, (left, top, right, bottom)


def assess_position(measured, reference):
    """세 축을 합친 거리로 판정한다. 소수점 반올림은 화면에 표시할 때만 한다."""
    error = dist(measured, reference)
    if not isfinite(error):
        raise MeasurementUnavailable("좌표 수신값 확인 필요")
    return error, "PASS" if error <= POSITION_LIMIT else "FAIL"
