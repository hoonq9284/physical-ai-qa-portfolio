"""Gazebo의 원본 점 배열을 로봇 베이스 기준 mm로 읽고 보이는 표면을 구분한다."""
from dataclasses import dataclass

import numpy as np
from services.clustering import inspection_surface

from automation.depth_verification import (
    CAMERA_IN_BASE, PART_HEIGHT, MeasurementUnavailable, measure_surface,
)

POINT_TOPIC = "/workcell/depth/points"

# 숫자는 렌더러 색상표의 인덱스다. 모든 유효점을 정확히 한 번만 집계한다.
TABLE, ARM, TOP, SIDE, OTHER, INSPECTION = range(6)


@dataclass(frozen=True)
class PointCloud:
    total: int
    positions: np.ndarray
    regions: np.ndarray
    part_status: str

    def selection(self, mode):
        if mode == "객체 분리":
            return self.regions == INSPECTION
        if mode == "부품만":
            return (self.regions == TOP) | (self.regions == SIDE)
        if mode == "윗면만":
            return self.regions == TOP
        return slice(None)


def read_positions(message):
    """행 여백과 점 사이의 색상·정렬 바이트를 건너뛰고 X, Y, Z 필드만 해석한다."""
    data = message.data
    if (message.width != 320 or message.height != 240
            or message.row_step < message.width * message.point_step
            or len(data) != message.height * message.row_step):
        raise ValueError("320 × 240 점 배열의 크기를 확인하세요")
    fields = {field.name: field for field in message.field}
    coordinates = []
    for axis in ("x", "y", "z"):
        field = fields.get(axis)
        if (field is None or field.count != 1 or field.datatype != field.FLOAT32
                or field.offset + 4 > message.point_step):
            raise ValueError("점의 X, Y, Z 필드를 확인하세요")
        values = np.ndarray((message.height, message.width), buffer=data,
                            dtype=">f4" if message.is_bigendian else "<f4",
                            offset=field.offset, strides=(message.row_step, message.point_step))
        coordinates.append(values)
    # Gazebo 카메라의 좌표 순서는 (정면, 왼쪽, 위)이다. 광학 좌표와 축이 다르다.
    return np.stack(coordinates, axis=-1) * 1000


def base_coordinates(message):
    """두 실습이 같은 단위와 축으로 Gazebo 카메라의 유효한 점을 읽는다."""
    raw = read_positions(message)
    valid = np.isfinite(raw).all(axis=2) & (raw[:, :, 0] > 0)
    depth = np.where(valid, raw[:, :, 0], np.nan)
    # 아래를 향하는 카메라에서 (정면, 왼쪽, 위)는 로봇 (-Z, +Y, +X) 방향이다.
    positions = raw[valid][:, [2, 1, 0]]
    positions[:, 2] *= -1
    positions += np.asarray(CAMERA_IN_BASE, dtype=np.float32)
    return positions, valid, depth


def classify(message, intrinsics):
    """이송 부품과 검사 구역의 윗면을 구분한다. 알 수 없는 점은 기타로 남긴다."""
    positions, valid, depth = base_coordinates(message)
    height = positions[:, 2]
    regions = np.full(len(positions), OTHER, dtype=np.uint8)
    regions[np.abs(height) <= 2] = TABLE
    # 이 작업대에서 부품보다 높은 점은 주로 그리퍼다. 들어 올린 물체도 포함될 수 있다.
    regions[height > PART_HEIGHT + 2] = ARM
    regions[inspection_surface(positions)] = INSPECTION

    try:
        if not intrinsics:
            raise MeasurementUnavailable("카메라 설정 수신 대기")
        # 깊이 카메라 탭과 동일한 가림·면적 검사를 통과한 윗면만 사용한다.
        surface = measure_surface(depth, intrinsics)
    except MeasurementUnavailable as error:
        return PointCloud(valid.size, positions, regions, str(error))

    left, top, right, bottom = surface.bounds
    rows, columns = np.nonzero(valid)
    inside = (left <= columns) & (columns <= right) & (top <= rows) & (rows <= bottom)
    regions[inside & (np.abs(height - PART_HEIGHT) <= 2)] = TOP
    # 카메라가 수직이어도 화면 중심에서 벗어난 부품의 옆면은 일부 보인다.
    # 60 × 40mm 부품의 반대각선 안쪽에 한 화소의 여유를 두고, 실제 수신한 점만 고른다.
    radius = np.hypot(30, 20) + 2.5
    near = ((positions[:, 0] - surface.base[0]) ** 2 +
            (positions[:, 1] - surface.base[1]) ** 2 <= radius ** 2)
    regions[near & (height > 2) & (height < PART_HEIGHT - 2) & (regions == OTHER)] = SIDE
    return PointCloud(valid.size, positions, regions, "")
