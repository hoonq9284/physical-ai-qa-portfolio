"""검사 구역 윗면의 측정점을 3차원 거리로 묶는다. 좌표와 연결 거리 단위는 mm다."""
import numpy as np


def inspection_surface(positions):
    """세 부품을 모두 포함하는 하나의 영역만 자른다. 개별 부품 위치는 사용하지 않는다."""
    horizontal, lateral, height = positions.T
    return ((650 <= horizontal) & (horizontal <= 760)
            & (-160 <= lateral) & (lateral <= 40)
            & (28 <= height) & (height <= 32))


def euclidean_clusters(points, distance):
    """연결 거리 이하인 이웃을 따라가며 묶은 원본 점 인덱스들을 반환한다."""
    if not np.isfinite(distance) or distance <= 0:
        raise ValueError("연결 거리는 유한한 양수여야 합니다")
    # 이 실습은 검사 구역의 윗면 약 1,200점만 처리한다. 전체 거리 행렬을 만들지 않는다.
    coordinates = np.asarray(points, dtype=np.float64)
    unassigned = np.ones(len(coordinates), dtype=bool)
    groups = []
    for seed in range(len(coordinates)):
        if not unassigned[seed]:
            continue
        unassigned[seed] = False
        members = [seed]
        # 새로 찾은 이웃도 차례로 검사한다. A와 C가 멀어도 A-B-C가 이어지면 한 묶음이다.
        cursor = 0
        while cursor < len(members):
            candidates = np.flatnonzero(unassigned)
            if not len(candidates):
                break
            difference = coordinates[candidates] - coordinates[members[cursor]]
            squared = np.einsum("ij,ij->i", difference, difference)
            neighbors = candidates[squared <= distance**2]
            unassigned[neighbors] = False
            members.extend(neighbors.tolist())
            cursor += 1
        groups.append(np.asarray(members))
    # 위에서 보기 화면의 왼쪽(+Y)부터 번호를 붙인다. 시점 회전으로 번호가 바뀌지 않는다.
    return sorted(groups, key=lambda group: -coordinates[group, 1].mean())
