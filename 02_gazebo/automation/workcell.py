"""Gazebo 물체 관측과 관절 명령. 부품 위치를 설정하는 서비스는 시험 준비 시에만 호출한다."""
import time
from collections import deque
from math import dist, isfinite
from threading import Lock

import rclpy
from gz.msgs10.boolean_pb2 import Boolean
from gz.msgs10.entity_pb2 import Entity
from gz.msgs10.entity_factory_pb2 import EntityFactory
from gz.msgs10.pose_pb2 import Pose
from gz.msgs10.pose_v_pb2 import Pose_V
from gz.transport13 import Node as GazeboNode
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectory

from automation.assessment import Frame, ObservationError, check_samples
from automation.part import part_description
from automation.plan import PART_CENTER
from services.joints import make_trajectory, read_positions


class Workcell:
    def __init__(self, node):
        self.node = node
        self.joints = None
        self.joint_time = self.pose_time = 0
        self.part_name = "orange_part"
        self.part_properties = (200, 1.0)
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
        for pose in message.pose:
            if pose.name in (part_name, "left_finger", "right_finger"):
                points[pose.name] = tuple(1000 * value for value in
                                          (pose.position.x, pose.position.y, pose.position.z))
        if len(points) != 3 or not all(isfinite(number) for point in points.values() for number in point):
            return
        stamp = message.header.stamp
        frame = Frame(stamp.sec + stamp.nsec / 1e9, points[part_name],
                      points["left_finger"], points["right_finger"])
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

    def configure_part(self, settings):
        """질량이나 마찰계수가 달라질 때만 Gazebo에서 실물 모델을 교체한다."""
        properties = (settings.mass_grams, settings.friction_coefficient)
        if properties == self.part_properties:
            return
        old = self.part_name
        new = "orange_part_alt" if old == "orange_part" else "orange_part"
        factory = EntityFactory(sdf=part_description(new, settings), allow_renaming=False)

        def request(action, message):
            ok, result = self.gazebo.request("/world/workcell/" + action + "/blocking",
                                             message, type(message), Boolean, 2000)
            return ok and result.data

        # 새 부품을 먼저 만든다. 생성에 실패하더라도 기존 부품은 남는다.
        if not request("create", factory):
            raise ObservationError("실습 부품 생성 실패")
        if not request("remove", Entity(name=old, type=Entity.MODEL)):
            request("remove", Entity(name=new, type=Entity.MODEL))
            raise ObservationError("기존 부품 제거 실패")
        with self.lock:
            self.part_name = new
            self.part_properties = properties
            self.pose_time = 0
        # 이전 부품 표본으로 새 시험을 시작하지 않는다.
        deadline = time.monotonic() + 2
        while not self.pose_time:
            rclpy.spin_once(self.node, timeout_sec=0.01)
            if time.monotonic() > deadline:
                raise ObservationError("교체된 부품 위치 수신 시간 초과")

    def prepare(self, settings):
        self.configure_part(settings)
        # 회차별로 독립적인 초기 조건을 만든다. 이후에는 중력과 접촉으로만 부품이 움직인다.
        for name, x, y, height in (
            ("pick_zone", settings.pick_x, settings.pick_y, 750.3),
            ("place_zone", settings.place_x, settings.place_y, 750.3),
            (self.part_name, settings.pick_x, settings.pick_y, PART_CENTER + 0.1),
        ):
            request = Pose(name=name)
            request.position.x, request.position.y, request.position.z = x/1000, y/1000, height/1000
            request.orientation.w = 1.0
            ok, response = self.gazebo.request("/world/workcell/set_pose", request, Pose, Boolean, 2000)
            if not ok or not response.data:
                raise ObservationError(f"{name} 초기 위치 설정 실패")
            self.process_pending()
        frame = self.observe_for(0.4)[-1]
        if dist(frame.part, (settings.pick_x, settings.pick_y, PART_CENTER)) > 1:
            raise ObservationError("부품 초기 위치 오차 1mm 초과")
        return frame

    def move(self, target, seconds, holding=False):
        self.process_pending()
        if not self.ready():
            raise ObservationError("동작 전 관절 또는 부품 상태 수신 중단")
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
        return self.observe_for(seconds + 0.30)
