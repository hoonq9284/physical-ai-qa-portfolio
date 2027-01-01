"""같은 윗면 점들로 축 정렬 상자와 최소 면적 회전 상자를 계산한다. 단위는 mm, 도다."""
from dataclasses import dataclass, replace
from math import atan2, ceil, degrees, dist, hypot, tan
from typing import NamedTuple

import numpy as np

from services.clustering import euclidean_clusters


class PartSize(NamedTuple):
    length: int
    width: int
    height: int


DEFAULT_SIZES = (PartSize(60, 40, 30),) * 3
SIZE_LIMITS = ((30, 100), (15, 80), (10, 50))
ANGLE_LIMIT = 3.0
# 고정 작업대 카메라의 가로 320픽셀, 수평 화각 0.84라디안, 베이스 기준 높이 900mm.
FOCAL_LENGTH_PIXELS = 320 / (2 * tan(0.84 / 2))
CAMERA_HEIGHT = 900


def rotation_centers(sizes):
    """세 부품이 어떤 각도에서도 겹치지 않게 대각선보다 10mm 넓은 간격을 확보한다."""
    if len(sizes) != 3:
        raise ValueError("세 부품의 치수가 필요합니다")
    for name, size in zip("ABC", sizes):
        if any(type(value) is not int or not low <= value <= high
               for value, (low, high) in zip(size, SIZE_LIMITS, strict=True)):
            raise ValueError(f"부품 {name}의 입력 범위를 확인하세요.")
        if size.width > size.length:
            raise ValueError(f"부품 {name}의 폭은 길이 이하여야 합니다.")
    gap = max(84, ceil(max(hypot(size.length, size.width) for size in sizes)) + 10)
    return tuple((705, 2 - index*gap) for index in range(3))


@dataclass(frozen=True)
class SurfaceMeasurement:
    points: np.ndarray
    aligned_corners: np.ndarray
    oriented_corners: np.ndarray
    spans: tuple
    length: float
    width: float
    center: tuple
    yaw: float | None


def direction_error(measured, reference):
    """앞뒤 표시가 없는 직사각형의 긴 변은 180°마다 같은 방향이다."""
    return abs((measured - reference + 90) % 180 - 90)


def resolution_angle(measurement):
    """긴 변 양 끝이 서로 반대로 한 픽셀씩 어긋난 경우의 각도다. 실습용 보류 기준이다."""
    pixel_spacing = (CAMERA_HEIGHT - measurement.center[2]) / FOCAL_LENGTH_PIXELS
    return degrees(atan2(2 * pixel_spacing, measurement.length))


def assess_direction(measurement, reference):
    """3°를 넘으면 합격시키지 않는다. 픽셀 간격으로 설명 가능한 초과분은 따로 표시한다."""
    if measurement.yaw is None:
        return None, "보류"
    error = direction_error(measurement.yaw, reference)
    if error <= ANGLE_LIMIT:
        return error, "PASS"
    if error <= resolution_angle(measurement):
        return error, "보류"
    return error, "FAIL"


def convex_outline(points):
    """안쪽 점을 제외하고 바깥 꼭짓점들을 순서대로 잇는다."""
    ordered = sorted(set(map(tuple, points)))

    def chain(vertices):
        outline = []
        for point in vertices:
            while len(outline) >= 2:
                first, second = outline[-2:]
                turn = ((second[0]-first[0]) * (point[1]-first[1])
                        - (second[1]-first[1]) * (point[0]-first[0]))
                if turn > 0:
                    break
                outline.pop()
            outline.append(point)
        return outline[:-1]

    return np.asarray(chain(ordered) + chain(reversed(ordered)))


def bounding_corners(lower, upper):
    return np.array([lower, (upper[0], lower[1]), upper, (lower[0], upper[1])])


def measure_surface_boxes(points):
    """실측 점만 사용한다. 설정 각도와 설계 치수를 상자 계산에 넣지 않는다."""
    points = np.asarray(points, dtype=float)
    if points.ndim != 2 or points.shape[1] != 3 or not np.isfinite(points).all():
        raise ValueError("세 축의 유효한 점이 필요합니다")
    planar = points[:, :2]
    outline = convex_outline(planar)
    if len(outline) < 3:
        raise ValueError("윗면의 넓이를 측정할 수 없습니다")
    lower, upper = planar.min(axis=0), planar.max(axis=0)

    # 최소 면적 직사각형의 한 변은 외곽선의 어느 한 구간과 평행하다.
    # 각 구간과 그 수직 방향으로 모든 꼭짓점을 투영해서 면적을 비교한다.
    edges = np.roll(outline, -1, axis=0) - outline
    unit = edges / np.linalg.norm(edges, axis=1, keepdims=True)
    perpendicular = np.column_stack((-unit[:, 1], unit[:, 0]))
    bases = np.stack((unit, perpendicular), axis=2)
    projected = outline @ bases
    minimum, maximum = projected.min(axis=1), projected.max(axis=1)
    sizes = maximum - minimum
    best = np.argmin(sizes.prod(axis=1))
    basis = bases[best]
    corners = bounding_corners(minimum[best], maximum[best]) @ basis.T
    width, length = sorted(sizes[best])
    if width < 1e-6:
        raise ValueError("윗면의 넓이를 측정할 수 없습니다")
    long_axis = basis[:, np.argmax(sizes[best])]
    yaw = degrees(atan2(long_axis[1], long_axis[0])) % 180
    # 한 픽셀 정도의 차이로 순서가 바뀔 수 있는 두 변은 방향 판정만 보류한다.
    if length - width < 2.5:
        yaw = None
    center = (*corners.mean(axis=0), float(np.median(points[:, 2])))
    return SurfaceMeasurement(planar, bounding_corners(lower, upper), corners,
                              tuple(upper - lower), length, width, center, yaw)


def measure_inspection_parts(positions, reference_centers, sizes=DEFAULT_SIZES):
    """검사 구역 전체를 한 번에 분리하고, 분리 후 위치로 A·B·C와 대응을 확인한다."""
    horizontal, lateral, height = positions.T
    # 각 구역에서 설정 높이 부근의 점만 골라 다른 부품의 옆면이 섞이지 않게 한다.
    # 경계 상자와 측정 높이는 입력값 대신 실제 관측한 좌표로 계산한다.
    if len(reference_centers) != 3 or len(sizes) != 3:
        raise ValueError("세 부품의 기준 위치와 치수가 필요합니다")
    surface_mask = np.zeros(len(positions), dtype=bool)
    half_spacing = abs(reference_centers[0][1] - reference_centers[1][1]) / 2
    for (center_x, center_y), size in zip(reference_centers, sizes):
        surface_mask |= ((np.abs(horizontal - center_x) < half_spacing)
                         & (np.abs(lateral - center_y) < half_spacing)
                         & (np.abs(height - size.height) <= 2))
    surface = positions[surface_mask]
    groups = euclidean_clusters(surface, 5)
    if len(groups) != 3:
        raise ValueError(f"분리된 윗면 {len(groups)}개 · 부품 3개 확인 필요")
    results = []
    for group, reference, size in zip(groups, reference_centers, sizes):
        pixel_size = (CAMERA_HEIGHT - size.height) / FOCAL_LENGTH_PIXELS
        expected_count = size.length * size.width / pixel_size**2
        if not 0.75 * expected_count <= len(group) <= 1.25 * expected_count:
            raise ValueError("윗면 점 수 확인 필요 · 가림 또는 병합 가능")
        measured = measure_surface_boxes(surface[group])
        if size.length == size.width:
            measured = replace(measured, yaw=None)
        if dist(measured.center[:2], reference) > 5:
            raise ValueError("기준 위치와 관측한 부품의 대응 확인 필요")
        results.append(measured)
    return results
