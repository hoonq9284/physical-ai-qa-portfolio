"""Gazebo 물체 관측과 관절 명령. 부품 위치를 설정하는 서비스는 시험 준비 시에만 호출한다."""
import time
from collections import deque
from math import atan2, cos, degrees, dist, isfinite, radians, sin
from threading import Lock

import rclpy
from gz.msgs10.boolean_pb2 import Boolean
from gz.msgs10.empty_pb2 import Empty
from gz.msgs10.entity_pb2 import Entity
from gz.msgs10.entity_factory_pb2 import EntityFactory
from gz.msgs10.pointcloud_packed_pb2 import PointCloudPacked
from gz.msgs10.pose_pb2 import Pose
from gz.msgs10.pose_v_pb2 import Pose_V
from gz.msgs10.scene_pb2 import Scene
from gz.transport13 import Node as GazeboNode
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectory

from automation.assessment import Frame, ObservationError, check_samples
from automation.part import part_description
from automation.plan import PART_CENTER
from services.joints import make_trajectory, read_positions
from services.point_cloud import POINT_TOPIC


def part_direction(rotation):
    """수평 부품의 실제 회전각. 카메라 인식과 독립된 Gazebo 검증 기준이다."""
    x, y, z, w = rotation.x, rotation.y, rotation.z, rotation.w
    if not (abs(x*x + y*y + z*z + w*w - 1) <= 0.001 and x*x + y*y <= 0.00005):
        return None
    return degrees(atan2(2 * (w*z + x*y), 1 - 2 * (y*y + z*z)))


class Workcell:
    def __init__(self, node):
        self.node = node
        self.joints = None
        self.joint_time = self.pose_time = 0
        self.part_name = "orange_part"
        self.part_properties = (200, 1.0)
        self.pending_replacement = None
        self.fence_pending = False
        self.conveyor_pending = False
        self.command_count = 0
        self.frames = deque(maxlen=2000)
        self.lock = Lock()
        self.commands = node.create_publisher(JointTrajectory, "/workcell_controller/joint_trajectory", 1)
        node.create_subscription(JointState, "/joint_states", self.observe_joints, qos_profile_sensor_data)
        self.gazebo = GazeboNode()
        self.gazebo.subscribe(Pose_V, "/world/workcell/dynamic_pose/info", self.observe_world)

    def observe_joints(self, message):
        values = read_positions(message)
        if values is not None:
            self.joints = values
            self.joint_time = time.monotonic()

    def observe_world(self, message):
        # 이 모델의 원점은 월드 원점이다. 부품은 모델 위치, 손가락은 팔 모델 기준 링크 위치다.
        part_name = self.part_name
        points = {}
        part_yaw = None
        for pose in message.pose:
            if pose.name == part_name:
                part_yaw = part_direction(pose.orientation)
            if pose.name in (part_name, "left_finger", "right_finger"):
                points[pose.name] = tuple(1000 * value for value in
                                          (pose.position.x, pose.position.y, pose.position.z))
        if len(points) != 3 or not all(isfinite(number) for point in points.values() for number in point):
            return
        stamp = message.header.stamp
        frame = Frame(stamp.sec + stamp.nsec / 1e9, points[part_name],
                      points["left_finger"], points["right_finger"], part_yaw)
        # Gazebo 수신 스레드와 ROS 실행 스레드가 동시에 같은 표본을 변경하지 않게 한다.
        with self.lock:
            if part_name != self.part_name:
                return
            # 월드 시간이 초기화된 경우 기존 회차의 표본과 뒤섞지 않는다.
            if self.frames and frame.seconds < self.frames[-1].seconds:
                self.frames.clear()
            if not self.frames or frame.seconds > self.frames[-1].seconds:
                self.frames.append(frame)
                self.pose_time = time.monotonic()

    def ready(self):
        return (self.joints is not None and time.monotonic() - self.joint_time < 0.5
                and time.monotonic() - self.pose_time < 0.5 and self.commands.get_subscription_count() > 0)

    def process_pending(self):
        # set_pose가 응답을 기다리는 동안 쌓인 관절 메시지를 먼저 처리한다.
        # ready()는 ROS 콜백 안에서도 호출되므로 그 안에서는 다시 spin하지 않는다.
        for _ in range(qos_profile_sensor_data.depth):
            rclpy.spin_once(self.node, timeout_sec=0)

    def observe_for(self, seconds):
        self.process_pending()
        # 시뮬레이션이 느려져도 실제 물리 계산 시간이 경과해야 다음 단계로 넘어간다.
        if not self.ready():
            raise ObservationError("관절·부품 상태 또는 제어기 연결 확인 필요")
        with self.lock:
            first = self.frames[-1]
        deadline = time.monotonic() + seconds * 4 + 3
        while True:
            with self.lock:
                latest = self.frames[-1]
            if latest.seconds < first.seconds:
                raise ObservationError("시뮬레이션 시계 초기화")
            if latest.seconds >= first.seconds + seconds:
                break
            rclpy.spin_once(self.node, timeout_sec=0.01)
            if time.monotonic() > deadline or not self.ready():
                raise ObservationError("관절 또는 시뮬레이션 상태 수신 시간 초과")
        with self.lock:
            samples = [frame for frame in self.frames if frame.seconds >= first.seconds]
        if not samples or samples[0] != first:
            raise ObservationError("단계 시작 표본 누락")
        check_samples(samples)
        return samples

    def latest_frame(self):
        with self.lock:
            return self.frames[-1]

    def remove_part(self, name):
        message = Entity(name=name, type=Entity.MODEL)
        ok, result = self.gazebo.request("/world/workcell/remove/blocking", message,
                                         Entity, Boolean, 2000)
        return ok and result.data

    def scene_names(self):
        ok, scene = self.gazebo.request("/world/workcell/scene/info", Empty(), Empty, Scene, 2000)
        if not ok:
            raise ObservationError("교체 후 부품 목록 확인 실패")
        return {model.name for model in scene.model}

    def wait_for_part(self, name, present):
        # blocking 서비스 응답 직후에도 장면 목록은 직전 물리 프레임일 수 있다.
        deadline = time.monotonic() + 1
        while (name in self.scene_names()) != present:
            if time.monotonic() >= deadline:
                raise ObservationError("부품 목록 갱신 시간 초과 · 다음 시험에서 상태 재확인")
            time.sleep(0.02)

    def install_fence(self, description):
        """계획 검사를 통과한 회차에만 고정 장애물을 설치하고 물리 장면에 나타나는지 확인한다."""
        if "transfer_fence" in self.scene_names():
            # 이전 회차에서 사용한 전용 모델이다. 정리 후 다음 요청부터 다시 계획한다.
            self.fence_pending = True
            raise ObservationError("이전 이송 펜스 발견 · 이번 회차 중단")
        self.fence_pending = True
        factory = EntityFactory(sdf=description, allow_renaming=False)
        ok, result = self.gazebo.request("/world/workcell/create/blocking", factory,
                                         EntityFactory, Boolean, 2000)
        if not ok or not result.data:
            raise ObservationError("펜스 생성 확인 실패")
        self.wait_for_part("transfer_fence", present=True)

    def remove_fence(self):
        # 생성이나 제거 응답이 없으면 다음 명령을 허용하지 않는다.
        if not self.remove_part("transfer_fence"):
            raise ObservationError("펜스 제거 확인 실패 · 시뮬레이터 초기화 필요")
        self.wait_for_part("transfer_fence", present=False)
        self.fence_pending = False

    def reconcile_parts(self):
        """제거 응답이 유실될 수 있다. 실제로 둘 다 남았을 때만 새 부품을 제거한다."""
        new, properties = self.pending_replacement
        names = self.scene_names()
        if self.part_name in names:
            if new in names:
                if not self.remove_part(new):
                    raise ObservationError("기존 부품 제거 및 새 부품 정리 실패 · 다음 시험에서 정리 재시도")
                self.wait_for_part(new, present=False)
        elif new in names:
            # 기존 부품이 이미 사라진 경우에는 남은 부품을 유지하고 관측 대상을 맞춘다.
            self.activate_part(new, properties)
        else:
            raise ObservationError("교체 후 부품 없음 · 시뮬레이터 재시작 필요")
        self.pending_replacement = None

    def configure_part(self, settings):
        """질량이나 마찰계수가 달라질 때만 Gazebo에서 실물 모델을 교체한다."""
        # 이전 교체가 불확실하면 동일한 설정으로 다시 실행할 때도 정리를 먼저 끝낸다.
        if self.pending_replacement is not None:
            self.reconcile_parts()
        properties = (settings.mass_grams, settings.friction_coefficient)
        if properties == self.part_properties:
            return
        old = self.part_name
        new = "orange_part_alt" if old == "orange_part" else "orange_part"
        factory = EntityFactory(sdf=part_description(new, settings), allow_renaming=False)

        # 생성 응답을 받지 못한 경우도 다음 실행에서 실제 생성 여부를 확인한다.
        self.pending_replacement = (new, properties)
        ok, result = self.gazebo.request("/world/workcell/create/blocking", factory,
                                         EntityFactory, Boolean, 2000)
        if not ok or not result.data:
            raise ObservationError("실습 부품 생성 실패")
        self.wait_for_part(new, present=True)
        if not self.remove_part(old):
            self.reconcile_parts()
            raise ObservationError("기존 부품 제거 확인 실패 · 이번 시험 중단")
        self.activate_part(new, properties)

    def activate_part(self, new, properties):
        with self.lock:
            # 실물이 하나로 확정된 순간 정리 대상을 해제한다. 위치 수신이 늦어져도
            # 다음 요청이 현재 사용하는 부품을 교체 잔여물로 판단하면 안 된다.
            self.pending_replacement = None
            self.part_name = new
            self.part_properties = properties
            self.frames.clear()
            self.pose_time = 0
        # 이전 부품 표본으로 새 시험을 시작하지 않는다.
        deadline = time.monotonic() + 2
        while not self.pose_time:
            rclpy.spin_once(self.node, timeout_sec=0.01)
            if time.monotonic() > deadline:
                raise ObservationError("교체된 부품 위치 수신 시간 초과")

    def set_model_pose(self, name, x, y, height, angle=0):
        """시험 준비 때만 위치를 지정한다. 주행과 파지 중에는 물리 엔진이 부품을 움직인다."""
        request = Pose(name=name)
        request.position.x, request.position.y, request.position.z = x/1000, y/1000, height/1000
        request.orientation.z = sin(radians(angle)/2)
        request.orientation.w = cos(radians(angle)/2)
        ok, response = self.gazebo.request("/world/workcell/set_pose", request, Pose, Boolean, 2000)
        if not ok or not response.data:
            raise ObservationError(f"{name} 초기 위치 설정 실패")
        self.process_pending()

    def prepare(self, settings, *, part_x=None, support_height=0):
        self.configure_part(settings)
        # 회차별로 독립적인 초기 조건을 만든다. 이후에는 중력과 접촉으로만 부품이 움직인다.
        source = (settings.pick_x if part_x is None else part_x, settings.pick_y, PART_CENTER + support_height)
        self.set_model_pose("pick_zone", settings.pick_x, settings.pick_y, 750.3)
        self.set_model_pose("place_zone", settings.place_x, settings.place_y, 750.3)
        self.set_model_pose(self.part_name, source[0], source[1], source[2] + 0.1, settings.part_angle)
        frame = self.observe_for(0.4)[-1]
        if dist(frame.part, source) > 1:
            raise ObservationError("부품 초기 위치 오차 1mm 초과")
        if settings.vision_guided and (frame.part_yaw is None or
                abs((frame.part_yaw - settings.part_angle + 180) % 360 - 180) > 0.1):
            raise ObservationError("부품 초기 각도 확인 실패")
        return frame

    def capture(self, start, minimum_age=0.25):
        """준비 완료 후 새 점군 한 장과 같은 시점의 부품 기준값을 짝짓는다."""
        received = deque(maxlen=1)

        def observe(message):
            stamp = message.header.stamp
            seconds = stamp.sec + stamp.nsec / 1e9
            # 4Hz 카메라가 위치 초기화 도중 만들던 프레임은 사용하지 않는다.
            if seconds >= start.seconds + minimum_age:
                received.append((seconds, message))

        if not self.gazebo.subscribe(PointCloudPacked, POINT_TOPIC, observe):
            raise ObservationError("점군 구독 실패")
        try:
            deadline = time.monotonic() + 4
            while time.monotonic() < deadline:
                rclpy.spin_once(self.node, timeout_sec=0.01)
                if not self.ready() or self.latest_frame().seconds < start.seconds:
                    raise ObservationError("측정 중 시계 초기화 또는 상태 수신 중단")
                if not received:
                    continue
                seconds, message = received[-1]
                with self.lock:
                    age = self.frames[-1].seconds - seconds
                    if not 0 <= age <= 0.5:
                        continue
                    reference = min(self.frames, key=lambda frame: abs(frame.seconds - seconds))
                if abs(reference.seconds - seconds) > 0.02 or reference.part_yaw is None:
                    raise ObservationError("촬영 시각의 부품 위치·방향 누락")
                return message, reference
            raise ObservationError("새 카메라 점군 수신 시간 초과")
        finally:
            self.gazebo.unsubscribe(POINT_TOPIC)

    def move(self, target, seconds, holding=False, transfer_path=None):
        self.process_pending()
        if not self.ready():
            raise ObservationError("동작 전 관절 또는 부품 상태 수신 중단")
        if transfer_path is not None:
            from automation.transfer import transfer_command
            command = transfer_command(self.joints, transfer_path, target, seconds)
            self.commands.publish(command)
            self.command_count += 1
            return self.observe_for(seconds + 0.30)
        command = make_trajectory(self.joints, target)
        endpoint = command.points[0]
        endpoint.time_from_start.sec = int(seconds)
        endpoint.time_from_start.nanosec = round((seconds % 1) * 1e9)
        if holding:
            # 접촉으로 실제 폭은 40mm이다. 새 단계 시작점에도 닫힘 명령을 유지한다.
            start = make_trajectory(self.joints, (*self.joints[:6], target[-1])).points[0]
            start.time_from_start.sec = 0
            command.points.insert(0, start)
        for point in command.points:
            # 이송 직후 급정지할 때 생기던 미끄러짐을 줄이기 위해 종단 속도·가속도를 지정한다.
            point.velocities = [0.0] * len(point.positions)
            point.accelerations = [0.0] * len(point.positions)
        self.commands.publish(command)
        self.command_count += 1
        return self.observe_for(seconds + 0.30)
