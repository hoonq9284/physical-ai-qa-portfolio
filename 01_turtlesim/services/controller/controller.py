"""웹 요청을 주행 명령으로 변환하고 Turtlesim이 보낸 자세를 기록한다."""

import math
import time
from collections import deque
from datetime import datetime, timezone

import rclpy
from crossing import choose_crossing, pedestrian_at, select_table, stop_signal_due
from drive_log import DriveLog
from evaluation import MAXIMUM_SAMPLE_GAP_SECONDS, evaluate_run, summarize, verdict
from geometry_msgs.msg import Twist
from motion import (
    MANUAL_COMMAND_LIFETIME_SECONDS,
    command_velocity,
    motion_schedule,
    planned_command,
)
from navigation import Navigator
from rclpy.node import Node
from restaurant import blocked
from scenarios import STOPPING
from std_srvs.srv import Empty
from turtlesim.msg import Pose
from web_interface import ControlServer


class MotionController(Node):
    def __init__(self, server):
        super().__init__("motion_controller")
        self.server = server
        self.drive_log = None
        self.interruption = None
        self.layout = self.navigator = self.plan = self.guard = None
        # cmd_vel은 속도 명령(Command Velocity), pose는 가상 서빙 로봇이 알려 주는 위치와 방향이다.
        self.velocity_publisher = self.create_publisher(Twist, "/turtle1/cmd_vel", 10)
        self.create_subscription(Pose, "/turtle1/pose", self.receive_pose, 1)
        self.reset_service = self.create_client(Empty, "/reset")
        self.reset_request = None
        self.latest_pose = self.start_pose = None
        self.last_received_seconds = self.manual_deadline = 0
        self.next_snapshot_seconds = 0
        self.status = "waiting"
        self.completed_pose_available = True
        self.command = "stop"
        self.parameters = self.experiment_id = None
        self.results = []
        self.summary = summarize([])
        # 서빙 주행은 한 회 최대 120초까지 관찰한다. 수동 주행 시에는 오래된 기록을 버린다.
        self.samples = deque(maxlen=6500)
        self.create_timer(0.02, self.update)

    def receive_pose(self, pose):
        self.latest_pose = pose
        self.last_received_seconds = time.monotonic()

    def position(self):
        return self.latest_pose.x - self.start_pose.x, self.latest_pose.y - self.start_pose.y

    def publish_velocity(self, command, elapsed=None, speeds=None):
        # 자동 실험만 설정한 속도를 사용한다. 수동 주행은 일정한 기본 속도다.
        self.command = command
        settings = self.parameters if self.status == "automatic" else None
        self.forward_speed, self.rotation_speed = speeds or command_velocity(command, settings)
        # 다음 제어 주기보다 앞을 검사해 벽과 테이블에 닿기 전에 정지한다. 후진도 같은 기준이다.
        if self.layout and self.forward_speed and self.start_pose:
            position = self.position()
            distance = self.forward_speed * 0.075
            heading = self.latest_pose.theta
            ahead = (
                position[0] + distance * math.cos(heading),
                position[1] + distance * math.sin(heading),
            )
            self.guard = blocked(self.layout, position, ahead, 0.22)
            if self.guard:
                self.forward_speed = self.rotation_speed = 0.0
                self.command = command = "stop"
                if self.status == "automatic":
                    self.drive_log.emit(elapsed, "safety_stop", object=self.guard)
                    self.status = "completed"
        elif self.status == "manual" and self.rotation_speed:
            self.guard = None
        message = Twist()
        message.linear.x = float(self.forward_speed)
        message.angular.z = float(self.rotation_speed)
        self.velocity_publisher.publish(message)
        # 발행에 성공한 뒤에만 명령 이력을 남긴다. 초기화용 명령과 수동 주행은 제외한다.
        if self.drive_log and elapsed is not None:
            self.drive_log.command_sent(elapsed, command, self.forward_speed, self.rotation_speed)

    def publish_state(self, **extra):
        # 여러 회차의 결과는 요약만 포함하고, 화면에서 그릴 현재 회차의 좌표만 보낸다.
        state = {
            "status": self.status,
            "guard": self.guard,
            "parameters": self.parameters,
            "experiment_id": self.experiment_id,
            "results": self.results,
            "summary": self.summary,
        }
        if self.status == "manual":
            state["manual_layout"] = self.layout
        if self.drive_log and self.experiment_id:
            state["plan"] = self.plan
            state["raw_log"] = self.drive_log.raw_log
            state["iteration"] = self.drive_log.iteration
        self.server.update_snapshot({**state, **extra})

    def begin_reset(self, now):
        # 매 회차는 같은 출발점에서 시작한다. 응답을 기다리는 동안에도 메시지를 수신한다.
        # 이전 회차가 /runs에 남아 있으므로 각 회차의 출력은 별도로 기록한다.
        if self.parameters and self.parameters.get("random_table"):
            previous = self.plan["table_number"] if self.plan else None
            self.plan = select_table(self.plans, previous)
        self.drive_log = (
            DriveLog(self.experiment_id, len(self.results) + 1) if self.experiment_id else None
        )
        self.guard = None
        self.interruption = None
        self.status = "resetting"
        self.publish_velocity("stop")
        self.reset_request = self.reset_service.call_async(Empty.Request())
        self.reset_deadline = now + 3
        self.start_pose = None
        self.publish_state()

    def start_recording(self, now):
        self.start_pose = self.latest_pose
        self.start_seconds = now
        self.started_at = datetime.now(timezone.utc).isoformat()  # noqa: UP017 - 로컬 Python 3.9 지원
        self.samples.clear()
        self.navigator = Navigator(self.parameters, self.plan) if self.parameters and self.plan else None
        self.crossing = None
        if self.parameters and self.parameters.get("obstacle"):
            self.crossing = choose_crossing(self.parameters, plan=self.plan)
        self.crossing_started_at = None
        self.crossing_start_position = None
        self.pedestrian = None
        self.blocked_since = None
        self.pause_seconds = 0
        self.next_snapshot_seconds = 0
        self.status = "automatic" if self.parameters else "manual"
        if self.drive_log:
            self.drive_log.emit(0.0, "run_started", parameters=self.parameters)
            if self.parameters.get("random_table"):
                horizontal, vertical = self.plan["path"][-1]
                self.drive_log.emit(
                    0.0,
                    "destination_selected",
                    table_number=self.plan["table_number"],
                    service_side=self.plan["service_side"],
                    target_x=horizontal,
                    target_y=vertical,
                    heading_degrees=self.plan["heading"],
                )
        self.publish_velocity("stop")

    def handle_command(self, request, now):
        command, received_seconds, parameters, identifier, plans = request
        if command in ("run", "reset"):
            self.layout = parameters.get("layout") if identifier else parameters
            self.parameters = parameters if identifier else None
            self.experiment_id = identifier
            self.plans = plans
            self.plan = plans[0] if identifier and not parameters.get("random_table") else None
            self.navigator = None
            self.server.runs = ()
            self.results, self.summary = [], summarize([])
            if identifier and not self.plan and not parameters.get("random_table"):
                self.schedule = motion_schedule(parameters)
            self.begin_reset(now)
            return

        # 뒤늦게 도착한 정지 명령은 속도만 0으로 유지한다. 수동 모드로 전환하지 않는다.
        if command == "stop" and self.status in ("stopped", "completed", "waiting"):
            self.publish_velocity("stop")
            return

        if self.status == "waiting":
            # 연결이 끊긴 동안 대기열에 남은 이동 명령은 복구 후에 실행하지 않는다.
            return

        # 정지 요청은 초기화 중에도 남은 반복을 취소한다. 끝난 회차만 통계에 남긴다.
        if self.status in ("resetting", "automatic") and command == "stop":
            elapsed = now - self.start_seconds if self.start_pose else 0.0
            if self.reset_request is not None:
                # 취소한 회차의 늦은 응답이나 시간 초과가 중단 원인을 바꾸면 안 된다.
                self.reset_request.cancel()
                self.reset_request = self.latest_pose = None
            self.status = "stopped"
            self.publish_velocity("stop", elapsed)
            if self.drive_log:
                self.drive_log.emit(elapsed, "run_cancelled")
            self.interruption = {
                "samples": list(self.samples) if self.start_pose else [],
                "crossing": self.crossing if self.start_pose else None,
            }
            self.publish_state(**self.interruption)
            return
        # 수동 주행은 배치 초기화를 거쳐야 한다. 접수 후 상태가 바뀐 명령도 적용하지 않는다.
        if self.status != "manual" or self.start_pose is None:
            return
        if command != "stop" and (
            not self.layout or (parameters is not None and parameters != self.layout)
        ):
            return
        # 대기열에서 지연된 수동 명령도 접수 시각으로부터 유효 시간을 계산한다.
        self.manual_deadline = received_seconds + MANUAL_COMMAND_LIFETIME_SECONDS
        self.publish_velocity(command if now < self.manual_deadline else "stop")

    def update(self):
        now = time.monotonic()
        while not self.server.commands.empty():
            self.handle_command(self.server.commands.get(), now)

        if self.reset_request is not None:
            if self.reset_request.done():
                self.reset_request.result()
            elif now < self.reset_deadline:
                return
            else:
                self.reset_request.cancel()
                self.status = "stopped"
                if self.drive_log:
                    self.drive_log.emit(0.0, "reset_timeout")
                self.interruption = {"error": "초기화 응답 시간이 초과되었습니다."}
                self.publish_state(**self.interruption)
            # 이전 회차의 마지막 수신값을 새 회차의 원점으로 쓰지 않는다.
            self.reset_request = self.latest_pose = None
            return

        if self.status == "resetting" and self.latest_pose is None and now < self.reset_deadline:
            return
        connected = (
            self.velocity_publisher.get_subscription_count() > 0
            and self.reset_service.service_is_ready()
        )
        pose_available = (
            connected and self.latest_pose is not None and now - self.last_received_seconds <= 0.5
        )
        if self.status == "completed":
            # 결과 판정은 이미 끝났다. 자세 수신 여부만 갱신하고 완료 기록과 로그는 그대로 둔다.
            # 짧은 단절 중에도 자동 검증 도구는 같은 실험 번호로 /runs를 읽을 수 있다.
            if self.completed_pose_available != pose_available:
                self.completed_pose_available = pose_available
                self.publish_state(**self.server.runs[-1], pose_available=pose_available)
            return
        # 초기화 취소·시간 초과 직후에는 이전 회차의 자세를 의도적으로 비웠다.
        # 실제 ROS 2 연결이 유지되는 동안 다음 자세가 오기 전에도 중단 결과를 보존한다.
        if connected and self.status == "stopped" and self.latest_pose is None:
            return
        if not pose_available:
            # 통신이 복구되어도 중단된 실험을 임의로 재개하지 않는다.
            if self.status != "waiting":
                elapsed = now - self.start_seconds if self.start_pose else 0.0
                active = self.status in ("automatic", "resetting") and self.drive_log is not None
                self.publish_velocity("stop", elapsed if active else None)
                if active:
                    self.drive_log.emit(elapsed, "connection_lost")
                    self.interruption = {
                        "error": f"{self.drive_log.iteration}회차 중 ROS 2 연결이 끊겨 주행을 중단했습니다.",
                        "samples": list(self.samples) if self.start_pose else [],
                        "crossing": self.crossing if self.start_pose else None,
                    }
                elif not self.interruption:
                    self.parameters = self.experiment_id = self.drive_log = None
                # 통신 단절은 매장 초기화가 아니다. 벽과 테이블의 기준 원점은 유지한다.
                self.status = "waiting"
                self.publish_state(**(self.interruption or {}))
            return
        if self.status == "waiting" and self.interruption:
            # 통신 복구는 새 주행 명령이 아니다. 완료한 회차만 집계하고 중단 사유를 유지한다.
            self.status = "stopped"
            self.publish_state(**self.interruption)
            return
        if self.status == "stopped":
            return
        if self.status == "waiting" and self.start_pose is not None:
            # 정지 상태로 복귀하고, 정지 전후의 좌표가 같아도 화면에 연결 복구를 알린다.
            self.status = "manual"
            self.next_snapshot_seconds = 0
        if self.start_pose is None:
            self.start_recording(now)

        elapsed = now - self.start_seconds
        if self.status == "automatic":
            if self.crossing:
                self.update_crossing(elapsed)
            if self.guard == "pedestrian":
                self.publish_velocity("stop", elapsed)
                self.status = "completed"
            elif self.navigator and elapsed >= 120:
                self.guard = "timeout"
                self.drive_log.emit(elapsed, "motion_timeout")
                self.publish_velocity("stop", elapsed)
                self.status = "completed"
            elif self.blocked_since is not None or (
                self.navigator and now - self.last_received_seconds > MAXIMUM_SAMPLE_GAP_SECONDS
            ):
                self.publish_velocity("stop", elapsed)
            elif self.navigator:
                command, linear, angular = self.navigator.command(
                    self.position(), self.latest_pose.theta, elapsed
                )
                self.publish_velocity(command, elapsed, (linear, angular))
                if (
                    self.navigator.finished_at is not None
                    and elapsed - self.navigator.finished_at >= 0.5
                ):
                    self.status = "completed"
            else:
                driving_seconds = elapsed - self.pause_seconds
                self.publish_velocity(planned_command(driving_seconds, self.schedule), elapsed)
                if driving_seconds >= self.schedule[-1][0]:
                    self.status = "completed"
        elif self.command != "stop" and now >= self.manual_deadline:
            self.publish_velocity("stop")
        elif self.status == "manual" and self.forward_speed:
            self.publish_velocity(
                self.command
                if now - self.last_received_seconds <= MAXIMUM_SAMPLE_GAP_SECONDS
                else "stop"
            )
        self.record_sample(elapsed, now)

    def update_crossing(self, elapsed):
        crossing = self.crossing
        position = self.position()
        if crossing["entry_seconds"] is None:
            # 서빙 주행은 경유점에서 회전하는 시간에 따라 횡단 시작 시각이 달라진다.
            index = crossing["segment"]
            if (
                self.navigator.index != index
                or math.dist(position, self.plan["path"][index]) > crossing["trigger_distance"]
            ):
                return
            crossing["entry_seconds"] = elapsed
        previously_blocked = self.pedestrian and self.pedestrian["blocking"]
        person = self.pedestrian = pedestrian_at(crossing, elapsed)
        # 진입 시각은 실제 보행자 위치로 기록한다. 제어기는 신호가 도착할 때까지
        # 원래 경로를 따라간다. 대기 중에도 좌표 수신과 충돌 검사를 계속한다.
        if person["blocking"]:
            if not previously_blocked:
                self.crossing_started_at = elapsed
                self.crossing_start_position = position
                self.drive_log.crossing_entered(elapsed, crossing)
            delay = self.parameters["stop_signal_delay_milliseconds"]
            if self.blocked_since is None and stop_signal_due(self.crossing_started_at, elapsed, delay):
                self.blocked_since = elapsed
                self.drive_log.emit(
                    elapsed,
                    "stop_signal_received",
                    configured_delay_ms=delay,
                    actual_delay_ms=(elapsed - self.crossing_started_at) * 1000,
                    displacement_m=math.dist(position, self.crossing_start_position),
                )
        elif previously_blocked:
            self.drive_log.crossing_exited(elapsed)
            if self.blocked_since is not None:
                self.pause_seconds = elapsed - self.blocked_since
                self.blocked_since = None

        # 가상 보행자와 수신한 로봇 중심 좌표가 접촉 범위에 들어온 즉시 회차를 끝낸다.
        separation = math.dist(position, (person["x"], person["y"]))
        if person["visible"] and separation <= STOPPING["collision_distance"] + 1e-12:
            self.guard = "pedestrian"
            self.drive_log.emit(
                elapsed,
                "collision",
                object="pedestrian",
                robot_x=position[0],
                robot_y=position[1],
                pedestrian_x=person["x"],
                pedestrian_y=person["y"],
                distance_m=separation,
                stop_signal_received=self.blocked_since is not None or self.pause_seconds > 0,
                verdict="FAIL",
            )

    def record_sample(self, elapsed, now):
        pose = self.latest_pose
        # 좌표는 출발점 기준이다. 명령한 속도와 수신한 자세는 서로 다른 출처에서 온다.
        observation = {
            "horizontal_position": pose.x - self.start_pose.x,
            "vertical_position": pose.y - self.start_pose.y,
            "heading_degrees": math.degrees(pose.theta),
            # 명령이 0이어도 실제 정지가 확인되기 전에는 정지 성능을 통과시키지 않는다.
            "measured_linear_speed": pose.linear_velocity,
            "measured_angular_speed": pose.angular_velocity,
            "commanded_forward_speed": self.forward_speed,
            "commanded_radians_per_second": self.rotation_speed,
        }
        if self.parameters and self.crossing:
            observation["pedestrian"] = self.pedestrian
        # 수동 주행에서 멈춰 있을 때는 같은 표본을 매번 쌓지 않는다.
        if (
            self.status == "manual"
            and self.samples
            and self.next_snapshot_seconds
            and all(self.samples[-1][key] == value for key, value in observation.items())
        ):
            return
        self.samples.append(
            dict(
                elapsed_seconds=elapsed,
                pose_age_seconds=now - self.last_received_seconds,
                **observation,
            )
        )
        # 사건을 20 ms 제어 주기마다 확인한다. 화면 갱신 주기가 길어도 사건이 누락되지 않는다.
        if self.drive_log:
            self.drive_log.observe_timing(self.samples[-1])
            self.drive_log.observe_pose(elapsed, self.samples[-1])
        if (
            now < self.next_snapshot_seconds
            and self.status != "completed"
            and not (self.status == "manual" and self.command == "stop")
        ):
            return
        self.next_snapshot_seconds = now + 0.1
        # 판정과 저장에는 전 표본을 사용한다. 진행 화면에는 0.1초 간격의 경로와 최신 자세를 보낸다.
        samples = list(self.samples)
        if self.status != "completed":
            samples = samples[:-1:5] + samples[-1:]
        current = {"started_at": self.started_at, "samples": samples}
        if self.parameters and self.crossing:
            current["crossing"] = self.crossing
        if self.status == "completed":
            # 실패한 회차도 남긴다. 재시도 성공으로 앞선 실패를 대체하지 않는다.
            record = dict(
                **current,
                status="completed",
                experiment_id=self.experiment_id,
                parameters=self.parameters,
                iteration=len(self.results) + 1,
            )
            if self.guard:
                record["guard"] = self.guard
            if self.plan:
                record["plan"] = self.plan
            report = evaluate_run(record)
            if "stopping" in report:
                self.drive_log.emit(
                    elapsed,
                    "stop_evaluated",
                    **{key: value for key, value in report["stopping"].items() if key != "reason"},
                )
            for key, comparison in report["speeds"].items():
                self.drive_log.emit(elapsed, "speed_evaluated", axis=key, **comparison)
            self.drive_log.complete(elapsed, verdict(report))
            self.server.runs += ({**record, "report": report, "raw_log": self.drive_log.raw_log},)
            self.results.append(report)
            self.summary = summarize(self.results)
            if len(self.results) < self.parameters["repetitions"]:
                self.begin_reset(now)
                return
            self.completed_pose_available = True
            current["report"] = report
            current["pose_available"] = True
        self.publish_state(**current)


def main():
    rclpy.init()
    server = ControlServer()
    controller = MotionController(server)
    server.start()
    try:
        rclpy.spin(controller)
    finally:
        server.shutdown()
        server.server_close()
        controller.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
