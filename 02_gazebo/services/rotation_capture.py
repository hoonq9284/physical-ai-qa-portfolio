"""Gazebo 검사 시편의 배치와 실측 프레임 수집. 로봇과 이송 부품에는 명령하지 않는다."""
from math import atan2, cos, degrees, isfinite, radians, sin
from re import fullmatch
from threading import Lock
from time import monotonic, sleep
from uuid import uuid4

from gz.msgs10.boolean_pb2 import Boolean
from gz.msgs10.empty_pb2 import Empty
from gz.msgs10.entity_pb2 import Entity
from gz.msgs10.entity_factory_v_pb2 import EntityFactory_V
from gz.msgs10.pointcloud_packed_pb2 import PointCloudPacked
from gz.msgs10.pose_v_pb2 import Pose_V
from gz.msgs10.scene_pb2 import Scene

from automation.rotation import DEFAULT_SIZES, rotation_centers
from services.point_cloud import POINT_TOPIC

POSE_TOPIC = "/world/workcell/pose/info"
SET_POSES = "/world/workcell/set_pose_vector/blocking"
PART_NAMES = ("inspection_left", "inspection_middle", "inspection_right")
DEFAULT_CENTERS = ((705, 2), (705, -50), (705, -122))
ROTATION_CENTERS = rotation_centers(DEFAULT_SIZES)
TRIAL_PREFIX = "rotation_sample_"


def set_parts(node, centers, angles, sizes=DEFAULT_SIZES, names=PART_NAMES):
    """세 모델을 한 번에 배치한다. 실제 반영 여부는 별도 자세 토픽에서 다시 확인한다."""
    request = Pose_V()
    for name, (horizontal, lateral), angle, size in zip(names, centers, angles, sizes, strict=True):
        pose = request.pose.add(name=name)
        pose.position.x = horizontal / 1000
        pose.position.y = lateral / 1000
        pose.position.z = (750 + size.height/2) / 1000
        # 수직축 회전을 Gazebo의 쿼터니언 형식으로 전달한다.
        half_angle = radians(angle) / 2
        pose.orientation.z = sin(half_angle)
        pose.orientation.w = cos(half_angle)
    if names != PART_NAMES:
        # 원본은 삭제하지 않고 상판 아래에 잠시 보관한다. 기본 배치 복원 시 다시 꺼낸다.
        for name, (horizontal, lateral) in zip(PART_NAMES, DEFAULT_CENTERS):
            pose = request.pose.add(name=name)
            pose.position.x, pose.position.y, pose.position.z = horizontal/1000, lateral/1000, 0.40
            pose.orientation.w = 1
    success, result = node.request(SET_POSES, request, Pose_V, Boolean, 1000)
    return success and result.data


def sample_description(name, size, lateral):
    """충돌 형상과 카메라에 보이는 형상 모두 같은 치수로 생성한다."""
    dimensions = " ".join(str(value/1000) for value in size)
    geometry = f"<geometry><box><size>{dimensions}</size></box></geometry>"
    return f"""<sdf version="1.9"><model name="{name}"><static>true</static>
        <pose>0.705 {lateral/1000} 0.53 0 0 0</pose><link name="sample">
        <collision name="block_collision">{geometry}</collision>
        <visual name="block">{geometry}
        <material><ambient>0.64 0.43 0.95 1</ambient><diffuse>0.64 0.43 0.95 1</diffuse></material>
        </visual></link></model></sdf>"""


def trial_models(node):
    """회전 실습 임시 모델만 찾는다. 이전 화면이 비정상 종료된 경우에도 정리할 수 있다."""
    success, scene = node.request("/world/workcell/scene/info", Empty(), Empty, Scene, 1000)
    if not success:
        raise RuntimeError("Gazebo 부품 목록 수신 실패")
    return {model.name: model for model in scene.model
            if fullmatch(TRIAL_PREFIX + r"[0-9a-f]{32}_[abc]", model.name)}


def wait_for_models(node, names):
    # 서비스 응답과 장면 목록 갱신 사이에 한두 프레임 차이가 있을 수 있다.
    deadline = monotonic() + 1
    while True:
        models = trial_models(node)
        if set(models) == set(names):
            return models
        if monotonic() >= deadline:
            raise RuntimeError("시편 목록 갱신 시간 초과")
        sleep(0.02)


def prepare_models(node, centers, sizes):
    """기본 시편은 재사용하고, 크기가 달라지면 별도 이름으로 검사 시편을 교체한다."""
    current = trial_models(node)
    for name in current:
        entity = Entity(name=name, type=Entity.MODEL)
        success, result = node.request("/world/workcell/remove/blocking", entity, Entity, Boolean, 1000)
        if not success or not result.data:
            raise RuntimeError("이전 검사 시편 정리 실패")
    if current:
        wait_for_models(node, ())
    if sizes == DEFAULT_SIZES:
        return PART_NAMES
    # 같은 이름을 재사용하면 렌더러가 이전 크기의 형상을 잠시 표시할 수 있다.
    prefix = TRIAL_PREFIX + uuid4().hex + "_"
    names = tuple(prefix + letter for letter in "abc")
    request = EntityFactory_V()
    for name, size, center in zip(names, sizes, centers, strict=True):
        request.data.add(sdf=sample_description(name, size, center[1]), allow_renaming=False)
    success, result = node.request("/world/workcell/create_multiple/blocking", request,
                                   EntityFactory_V, Boolean, 1500)
    if not success or not result.data:
        raise RuntimeError("검사 시편 생성 실패")
    models = wait_for_models(node, names)
    for name, size in zip(names, sizes):
        model = models[name]
        if not model.link or not model.link[0].visual:
            raise RuntimeError("검사 시편 형상 누락")
        actual = model.link[0].visual[0].geometry.box.size
        if any(abs(measured*1000-target) > 0.01 for measured, target in zip(
                (actual.x, actual.y, actual.z), size)):
            raise RuntimeError("생성된 부품의 치수가 입력과 다릅니다")
    return names


def confirmed_angles(message, centers, requested, sizes=DEFAULT_SIZES, names=PART_NAMES):
    """고정 시편도 포함하는 pose/info에서 위치와 방향이 모두 반영된 시점을 찾는다."""
    models = {pose.name: pose for pose in message.pose if pose.name in names}
    angles = []
    for name, (horizontal, lateral), target, size in zip(names, centers, requested, sizes, strict=True):
        if name not in models:
            return None
        pose = models[name]
        position, rotation = pose.position, pose.orientation
        if not all(isfinite(value) for value in (position.x, position.y, position.z,
                                                  rotation.x, rotation.y, rotation.z, rotation.w)):
            return None
        if (abs(position.x*1000 - horizontal) > 0.1 or abs(position.y*1000 - lateral) > 0.1
                or abs(position.z*1000 - (750 + size.height/2)) > 0.1
                or abs(rotation.x)+abs(rotation.y) > 1e-5
                or abs(rotation.z**2 + rotation.w**2 - 1) > 1e-5):
            return None
        angle = degrees(2 * atan2(rotation.z, rotation.w)) % 360
        # 명령 반영은 360° 주기다. 직사각형의 시각적 대칭은 측정 오차를 구할 때만 쓴다.
        if abs((angle - target + 180) % 360 - 180) > 0.01:
            return None
        angles.append(angle)
    return tuple(angles)


def timestamp(message):
    return message.header.stamp.sec + message.header.stamp.nsec / 1e9


class RotationCapture:
    """한 번의 설정에 대응하는 점군 한 장만 선택한다. 수신 스레드는 화면을 조작하지 않는다."""
    def __init__(self, node, centers, angles, sizes=DEFAULT_SIZES, names=PART_NAMES):
        self.node = node
        self.centers = centers
        self.requested = angles
        self.sizes = sizes
        self.names = names
        self.lock = Lock()
        self.confirmed_at = self.latest_pose = self.actual = self.image = None
        self.closed = False
        node.subscribe(Pose_V, POSE_TOPIC, self.observe_pose)
        node.subscribe(PointCloudPacked, POINT_TOPIC, self.observe_points)

    def observe_pose(self, message):
        actual = confirmed_angles(message, self.centers, self.requested, self.sizes, self.names)
        seconds = timestamp(message)
        with self.lock:
            if self.closed:
                return
            if actual is None or (self.latest_pose is not None and seconds < self.latest_pose):
                self.confirmed_at = self.image = None
            self.latest_pose = seconds
            self.actual = actual
            if actual is not None and self.confirmed_at is None:
                self.confirmed_at = seconds

    def observe_points(self, message):
        with self.lock:
            # 4Hz 카메라에서 명령 직후 렌더링 중이던 프레임은 건너뛴다.
            if (not self.closed and self.confirmed_at is not None and self.image is None
                    and timestamp(message) >= self.confirmed_at + 0.30):
                self.image = message

    def sample(self):
        with self.lock:
            if self.image is not None and self.latest_pose >= timestamp(self.image):
                return self.image, self.actual
            return None

    def close(self):
        with self.lock:
            self.closed = True
            self.image = None
        self.node.unsubscribe(POSE_TOPIC)
        self.node.unsubscribe(POINT_TOPIC)
