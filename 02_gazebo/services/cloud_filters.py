"""로봇 베이스 기준 mm 좌표에 적용하는 세 가지 점군 필터. 원본은 변경하지 않는다."""
from itertools import product

import numpy as np


def height_mask(points, lower, upper):
    """PassThrough — 두 경계를 포함한 Z 범위만 선택한다."""
    if lower > upper:
        raise ValueError("최소 높이가 최대 높이보다 큽니다")
    return (points[:, 2] >= lower) & (points[:, 2] <= upper)


def voxel_grid(points, regions, size):
    """Voxel Grid — 같은 정육면체 안의 점을 평균 좌표 하나로 바꾼다."""
    if size <= 0:
        raise ValueError("복셀 크기는 양수여야 합니다")
    if not len(points):
        return points, regions
    # 음수도 작은 쪽으로 내린다. 예를 들어 -1mm와 +1mm는 원점의 서로 다른 쪽이다.
    cells = np.floor(points / size).astype(np.int64)
    _, group, count = np.unique(cells, axis=0, return_inverse=True, return_counts=True)
    group = group.ravel()
    centers = np.column_stack([np.bincount(group, weights=axis) / count for axis in points.T])
    # 대표점 색상은 같은 칸에서 가장 많이 관측한 영역을 쓴다.
    votes = np.zeros((len(count), int(regions.max())+1), dtype=np.int32)
    np.add.at(votes, (group, regions), 1)
    return centers.astype(np.float32), votes.argmax(axis=1)


def radius_mask(points, radius, minimum_neighbors):
    """Radius Outlier Removal — 자신을 제외하고 반경 안에 충분한 이웃이 있는지 판정한다."""
    if radius <= 0 or minimum_neighbors < 1:
        raise ValueError("이웃 반경과 최소 이웃 수는 양수여야 합니다")
    if len(points) <= minimum_neighbors:
        return np.zeros(len(points), dtype=bool)

    # 같은 위치의 표본은 이웃 수에는 모두 포함하되 한 번만 거리 계산한다.
    points, original, weights = np.unique(points, axis=0, return_inverse=True, return_counts=True)
    # 모든 점 쌍을 비교하지 않도록 공간을 반경 크기의 칸으로 나눈다.
    # 가장자리에도 빈 칸을 하나씩 둬서 다음 행의 칸이 이웃으로 연결되지 않게 한다.
    cells = np.floor(points / radius).astype(np.int64)
    cells -= cells.min(axis=0)
    cells += 1
    dimensions = cells.max(axis=0) + 2
    keys = np.ravel_multi_index(cells.T, dimensions)
    order = keys.argsort()
    keys = keys[order]
    strides = (dimensions[1]*dimensions[2], dimensions[2], 1)
    offsets = [sum(a*b for a, b in zip(direction, strides))
               for direction in product((0, -1, 1), repeat=3)]
    counts = weights[order] - 1
    for offset in offsets:
        # 현재 칸과 인접한 26칸에 대해서만 실제 3차원 거리를 검사한다.
        queries = np.flatnonzero(counts < minimum_neighbors)
        if not len(queries):
            break
        target = keys[queries] + offset
        start = np.searchsorted(keys, target)
        end = np.searchsorted(keys, target, side="right")
        while True:
            active = (start < end) & (counts[queries] < minimum_neighbors)
            if not active.any():
                break
            queries, start, end = queries[active], start[active], end[active]
            difference = points[order[queries]] - points[order[start]]
            squared = np.einsum("ij,ij->i", difference, difference)
            counts[queries] += weights[order[start]] * ((queries != start) & (squared <= radius**2))
            start += 1
    keep = np.empty(len(points), dtype=bool)
    keep[order] = counts >= minimum_neighbors
    return keep[original.ravel()]
