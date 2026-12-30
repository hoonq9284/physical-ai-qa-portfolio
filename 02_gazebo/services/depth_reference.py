"""깊이 영상의 시각을 사이에 둔 Gazebo 관측으로 독립적인 윗면 중심을 얻는다."""
from collections import deque
from math import dist, isfinite
from threading import Lock

from gz.msgs10.camera_info_pb2 import CameraInfo
from gz.msgs10.pose_v_pb2 import Pose_V
from gz.transport13 import Node as GazeboNode

from automation.depth_verification import MeasurementUnavailable, PART_HEIGHT

POSE_TOPIC = "/world/workcell/dynamic_pose/info"
CAMERA_TOPIC = "/workcell/camera_info"
BASE_HEIGHT = 750  # 월드 좌표에서 로봇 베이스의 높이(mm)


def surface_center(message):
    # 질량이나 마찰계수를 변경하면 부품 이름이 바뀐다. 교체 도중 두 개가 보이면 보류한다.
    parts = [pose for pose in message.pose if pose.name in ("orange_part", "orange_part_alt")]
    if len(parts) != 1:
        return None
    part = parts[0]
    position, rotation = part.position, part.orientation
    # 부품의 로컬 +Z축을 월드 좌표로 회전한다. 기울어진 부품은 본 실습 범위 밖이다.
    x, y, z, w = rotation.x, rotation.y, rotation.z, rotation.w
    normal = (2*(x*z + w*y), 2*(y*z - w*x), 1 - 2*(x*x + y*y))
    if abs(x*x + y*y + z*z + w*w - 1) > 0.001 or normal[2] < 0.9999:
        return None
    center = (position.x*1000, position.y*1000, position.z*1000 - BASE_HEIGHT)
    top = tuple(value + axis * PART_HEIGHT/2 for value, axis in zip(center, normal))
    if not all(map(isfinite, top)) or abs(top[2] - PART_HEIGHT) > 1:
        return None
    return part.id, top


def reference_at(samples, seconds):
    """시뮬레이션 시각 기준 앞뒤 20ms 이내의 정지 표본만 보간한다."""
    for (start, before), (end, after) in zip(samples, samples[1:]):
        if start <= seconds <= end and end > start:
            if max(seconds-start, end-seconds) > 0.020000001:
                break
            if before is None or after is None or before[0] != after[0]:
                raise MeasurementUnavailable("수평으로 놓인 부품 한 개가 필요합니다")
            if dist(before[1], after[1]) > 0.1:
                raise MeasurementUnavailable("부품이 정지하면 다시 측정합니다")
            fraction = (seconds-start)/(end-start)
            return tuple(a + (b-a)*fraction for a, b in zip(before[1], after[1]))
    raise MeasurementUnavailable("동일 시점의 기준 좌표 수신 대기")


class ReferenceStream:
    """카메라 자동 검증을 볼 때만 구독한다. 측정값은 메모리에서만 잠시 유지한다."""
    def __init__(self):
        self.samples = deque(maxlen=120)
        self.lock = Lock()
        self.intrinsics = ()
        self.node = GazeboNode()
        self.node.subscribe(CameraInfo, CAMERA_TOPIC, self.camera_settings)
        self.node.subscribe(Pose_V, POSE_TOPIC, self.observe)

    def camera_settings(self, message):
        self.intrinsics = tuple(message.intrinsics.k) if (message.width, message.height) == (320, 240) else ()

    def observe(self, message):
        stamp = message.header.stamp
        seconds = stamp.sec + stamp.nsec / 1e9
        sample = surface_center(message)
        with self.lock:
            if self.samples and seconds < self.samples[-1][0]:
                self.samples.clear()
            self.samples.append((seconds, sample))

    def at(self, seconds):
        with self.lock:
            samples = tuple(self.samples)
        return reference_at(samples, seconds)

    def close(self):
        self.node.unsubscribe(POSE_TOPIC)
        self.node.unsubscribe(CAMERA_TOPIC)
