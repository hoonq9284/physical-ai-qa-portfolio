"""화면과 터미널에서 들어온 요청을 단일 ROS 2 노드가 순서대로 실행한다."""
import json
from dataclasses import asdict

import rclpy
from std_msgs.msg import String
from trajectory_msgs.msg import JointTrajectory

from automation.cycle import run_cycle
from automation.plan import Settings
from automation.workcell import Workcell
from services.joints import validate_manual


class Runner:
    def __init__(self, node):
        self.node = node
        self.cell = Workcell(node)
        self.pending = None
        self.manual_until = 0
        self.state = {"active": False}
        self.events = node.create_publisher(String, "/workcell/events", 20)
        node.create_subscription(String, "/workcell/start", self.request, 5)
        node.create_subscription(JointTrajectory, "/workcell/manual", self.manual, 1)
        # 새로 연결한 화면도 진행 중인지 알 수 있도록 현재 상태만 주기적으로 알린다.
        node.create_timer(0.25, self.heartbeat)

    def send(self, data, log=True):
        message = json.dumps(data, ensure_ascii=False, allow_nan=False)
        self.events.publish(String(data=message))
        if log:
            print(message, flush=True)

    def heartbeat(self):
        data = dict(self.state, event="state", ready=self.cell.ready())
        if data["ready"]:
            frame = self.cell.latest_frame()
            data.update(part=frame.part, gap=frame.gap)
        self.send(data, log=False)

    def manual(self, command):
        # 자동·수동 명령을 한 번에 하나만 전달하고 거절 사유는 요청한 화면에도 알린다.
        try:
            if self.state["active"]:
                raise ValueError("자동 이송 진행 중")
            if self.cell.fence_pending:
                raise ValueError("펜스 상태 미확인 · 시뮬레이터 초기화 필요")
            if self.cell.conveyor_pending:
                raise ValueError("컨베이어 상태 미확인 · 시뮬레이터 초기화 필요")
            if not self.cell.ready():
                raise ValueError("시뮬레이터 연결 대기")
            now = self.cell.latest_frame().seconds
            if now < self.manual_until:
                raise ValueError("수동 이동 진행 중")
            seconds = validate_manual(command)
        except ValueError as error:
            self.send(dict(event="rejected", source="manual", token=command.header.frame_id,
                           reason=str(error)))
            return
        command.header.frame_id = ""
        self.cell.commands.publish(command)
        self.manual_until = now + seconds + 0.15

    def request(self, message):
        token = None
        try:
            data = json.loads(message.data)
            if not isinstance(data, dict) or not isinstance(data.get("token"), str):
                raise ValueError("요청 식별자 필요")
            token = data["token"]
            settings = Settings(**data["settings"])
            if self.cell.fence_pending:
                raise ValueError("펜스 상태 미확인 · 시뮬레이터 초기화 필요")
            if self.cell.conveyor_pending:
                raise ValueError("컨베이어 상태 미확인 · 시뮬레이터 초기화 필요")
            if not self.cell.ready():
                raise ValueError("시뮬레이터 연결 대기")
            if self.state["active"] or self.cell.latest_frame().seconds < self.manual_until:
                raise ValueError("다른 동작이 진행 중입니다")
        except (ValueError, TypeError, KeyError) as error:
            self.send(dict(event="rejected", token=token, reason=str(error)))
            return
        self.state = dict(active=True, token=token, total=settings.repeats, number=1,
                          stage="준비", settings=asdict(settings))
        self.pending = settings
        self.send(dict(self.state, event="start"))

    def report(self, stage, frame=None, reason=None, vision=None, planning=None, conveyor=None):
        self.state["stage"] = stage
        if frame is None:
            self.heartbeat()
        else:
            data = dict(self.state, event="measurement", part=frame.part, gap=frame.gap,
                        simulation_seconds=frame.seconds, reason=reason)
            if vision is not None:
                data["vision"] = vision
            if planning is not None:
                data["planning"] = planning
            if conveyor is not None:
                data["conveyor"] = conveyor
            self.send(data)

    def run(self):
        while rclpy.ok():
            rclpy.spin_once(self.node, timeout_sec=0.1)
            if self.pending is None:
                continue
            settings, self.pending = self.pending, None
            for number in range(1, settings.repeats + 1):
                self.state["number"] = number
                result = run_cycle(self.cell, settings, self.report)
                self.send(dict(self.state, event="result", **result))
                if result["stop"]:
                    break
            self.state["active"] = False
            self.send(dict(self.state, event="end"))
            self.state = {"active": False}


if __name__ == "__main__":
    rclpy.init()
    Runner(rclpy.create_node("workcell_runner")).run()
