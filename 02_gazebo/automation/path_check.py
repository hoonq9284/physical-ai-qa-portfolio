"""수직 파지 후 수평 이송 구간만 MoveIt 2에서 검사한다. 제어 명령은 발행하지 않는다."""
from dataclasses import dataclass
from functools import lru_cache
from math import radians
from pathlib import Path
from tempfile import TemporaryDirectory

import planning_context
import xacro
from geometry_msgs.msg import Pose
from moveit.core import World
from moveit.core.collision_detection import CollisionRequest, CollisionResult
from moveit.core.planning_scene import PlanningScene
from moveit.core.robot_model import RobotModel
from moveit_msgs.msg import AttachedCollisionObject, CollisionObject
from shape_msgs.msg import SolidPrimitive

from automation.depth_verification import PART_HEIGHT
from automation.plan import FENCE_LIMITS, GRASP_CENTER, PART_CENTER, TRAVEL_CENTER, Settings, vertical_pose
from services.joints import JOINT_NAMES

TABLE_HEIGHT = PART_CENTER - PART_HEIGHT / 2
FENCE_CENTER_Y = -14
FENCE_THICKNESS = 12
FENCE_CENTER_X = 530
FENCE_LENGTH = 180
HEIGHT_INCREASES = (0, 30, 60)
INTERVALS = 200
PART_WIDTH = 40
PART_LENGTH = 60
FINGER_HEIGHT = 75
# arm.urdf.xacro의 gripper 원점에서 손가락 중심까지의 거리다. 이 자세에서 도구의 +Z는 아래다.
FINGER_OFFSET = 62.5
PART_OFFSET = FINGER_OFFSET + (GRASP_CENTER - PART_CENTER)


@dataclass(frozen=True)
class Sample:
    """작업대 기준 높이(mm)와 같은 관절 자세를 두 환경에서 검사한 결과."""
    center_y: float
    finger_bottom: float
    part_bottom: float
    robot_collision: bool
    loaded_collision: bool


@dataclass(frozen=True)
class Candidate:
    increase: int
    samples: tuple[Sample, ...]

    @property
    def robot_collision(self):
        return any(sample.robot_collision for sample in self.samples)

    @property
    def loaded_collision(self):
        return any(sample.loaded_collision for sample in self.samples)


def select_candidate(candidates):
    """부품 포함 경로를 기준으로 가장 낮은 후보를 고른다. 전부 막히면 선택하지 않는다."""
    return min((path for path in candidates if not path.loaded_collision),
               key=lambda path: path.increase, default=None)


@lru_cache(maxsize=1)
def robot_model():
    planning_context.initialize()
    # viewer와 자동 테스트는 Gazebo 서버의 /tmp 디렉터리를 공유하지 않는다.
    # 같은 원본을 펼쳐 한 번만 읽고, 각 검사에 필요한 환경은 별도로 생성한다.
    models = Path(__file__).resolve().parents[1] / "models"
    description = xacro.process_file(str(models / "arm.urdf.xacro"))
    with TemporaryDirectory() as directory:
        robot_file = Path(directory) / "arm.urdf"
        robot_file.write_text(description.toxml(), encoding="utf-8")
        return RobotModel(str(robot_file), str(models / "arm.srdf"))


def box(name, frame, center, dimensions):
    """실습 단위인 mm를 MoveIt 2 메시지의 m로 변환한다."""
    shape = CollisionObject(id=name, operation=CollisionObject.ADD)
    shape.header.frame_id = frame
    pose = Pose()
    pose.position.x, pose.position.y, pose.position.z = (value / 1000 for value in center)
    pose.orientation.w = 1.0
    shape.primitive_poses.append(pose)
    shape.primitives.append(SolidPrimitive(type=SolidPrimitive.BOX,
                                           dimensions=[value / 1000 for value in dimensions]))
    return shape


def planning_scene(fence_height, with_part):
    # Python 바인딩의 기본 World는 호출 간에 공유된다. 같은 이름의 펜스가 다른
    # 실험의 높이를 덮어쓰지 않도록 로봇 모델만 재사용하고 주변 물체는 분리한다.
    scene = PlanningScene(robot_model(), World())
    # 펜스는 월드에 고정한다. 중심 높이를 절반으로 잡아 바닥을 상판에 맞춘다.
    scene.apply_collision_object(box("fence", "world",
                                     (FENCE_CENTER_X, FENCE_CENTER_Y, TABLE_HEIGHT + fence_height / 2),
                                     (FENCE_LENGTH, FENCE_THICKNESS, fence_height)))
    if not scene.knows_frame_transform("fence"):
        raise RuntimeError("계획 환경에 펜스가 없습니다.")
    if with_part:
        # 부품은 손가락 사이에서 미끄러지지 않는다고 가정한다. 도구의 X축이 짧은 변이다.
        part = box("orange_part", "gripper", (0, 0, PART_OFFSET),
                   (PART_WIDTH, PART_LENGTH, PART_HEIGHT))
        attached = AttachedCollisionObject(link_name="gripper", object=part,
                                           touch_links=["left_finger", "right_finger"])
        if not scene.process_attached_collision_object(attached) or not scene.knows_frame_transform("orange_part"):
            raise RuntimeError("계획 환경에서 부품을 그리퍼에 연결하지 못했습니다.")
    return scene


def collision_at(scene, joints, request):
    state = scene.current_state
    state.joint_positions = joints
    state.update()
    # 이전 자세에서 검출한 충돌이 다음 자세의 결과로 남지 않게 매번 새로 만든다.
    result = CollisionResult()
    scene.check_collision(request, result)
    return result.collision


def inspect_paths(fence_height):
    """기본 실습의 출발·도착점과 부품 각도 30°를 고정하고 이송 높이만 바꾼다."""
    if type(fence_height) is not int or not FENCE_LIMITS[0] <= fence_height <= FENCE_LIMITS[1]:
        raise ValueError("펜스 높이 범위를 확인하세요.")
    settings = Settings(vision_guided=True, part_angle=30)
    robot = planning_scene(fence_height, False)
    loaded = planning_scene(fence_height, True)
    request = CollisionRequest()
    candidates = []
    for increase in HEIGHT_INCREASES:
        # 양쪽 모두 실제 부품 폭 40mm에 손가락이 닿은 자세를 사용해 부품 유무만 비교한다.
        arguments = (TRAVEL_CENTER + increase, PART_WIDTH, settings.part_angle)
        start = vertical_pose(settings.pick_x, settings.pick_y, *arguments)
        end = vertical_pose(settings.place_x, settings.place_y, *arguments)
        samples = []
        for index in range(INTERVALS + 1):
            # 관절각 사이의 진행률이다. 경과 시간이나 공간상의 직선 거리 비율과 다르다.
            fraction = index / INTERVALS
            angles = [radians(a + fraction * (b - a)) for a, b in zip(start[:6], end[:6])]
            joints = dict(zip(JOINT_NAMES, angles + [PART_WIDTH / 2000] * 2))
            robot_collision = collision_at(robot, joints, request)
            loaded_collision = collision_at(loaded, joints, request)
            # 수직 자세에서 손가락과 부품의 실제 모델 중심을 순기구학으로 구한다.
            # 높이 차이는 화면 설명용이다. 판정은 위의 3차원 충돌 검사가 담당한다.
            finger = loaded.current_state.get_global_link_transform("left_finger")
            part = loaded.get_frame_transform("orange_part")
            samples.append(Sample(float(part[1, 3]) * 1000,
                                  float(finger[2, 3]) * 1000 - TABLE_HEIGHT - FINGER_HEIGHT / 2,
                                  float(part[2, 3]) * 1000 - TABLE_HEIGHT - PART_HEIGHT / 2,
                                  robot_collision, loaded_collision))
        candidates.append(Candidate(increase, tuple(samples)))
    return tuple(candidates)
