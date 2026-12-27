"""자동 주행 한 회의 이벤트를 표준 출력과 화면에 동일하게 전달한다."""

import json
from datetime import datetime, timezone

from evaluation import observation_gap


class DriveLog:
    def __init__(self, experiment_id, iteration):
        self.experiment_id = experiment_id
        self.iteration = iteration
        self.raw_log = ""
        self.sequence = 0
        self.previous_sample_seconds = 0.0
        self.gap_active = False
        self.last_command = None
        self.command_seconds = 0.0
        self.confirmed_stop = False
        self.stop_pending = False
        self.resume_pending = False

    def emit(self, elapsed_seconds, event, **details):
        # elapsed_seconds는 제어 주기의 경과 시간이다. UTC는 컨테이너 간 대조에 사용한다.
        # 한 주기에 명령과 횡단이 같이 발생할 수 있으므로 순번으로 순서를 구분한다.
        self.sequence += 1
        entry = {
            "source": "motion_controller",
            "experiment_id": self.experiment_id,
            "iteration": self.iteration,
            "sequence": self.sequence,
            "timestamp": datetime.now(timezone.utc).isoformat(timespec="milliseconds"),  # noqa: UP017 - 로컬 Python 3.9 지원
            "elapsed_seconds": elapsed_seconds,
            "event": event,
            **details,
        }
        # 한 번만 직렬화한다. 마지막 줄바꿈까지 표준 출력과 회차별 원문이 같다.
        line = json.dumps(entry, ensure_ascii=False, allow_nan=False, separators=(",", ":")) + "\n"
        print(line, end="", flush=True)
        self.raw_log += line

    def command_sent(self, elapsed, command, linear_speed, angular_speed):
        # ROS 2는 같은 속도 명령을 계속 발행한다. 로그에는 명령이나 값이 바뀔 때만 남긴다.
        current = (command, linear_speed, angular_speed)
        if self.last_command == current:
            return
        self.last_command = current
        self.command_seconds = elapsed
        self.stop_pending = command == "stop"
        if self.stop_pending:
            self.confirmed_stop = False
        self.emit(
            elapsed,
            "command_sent",
            command=command,
            commanded_forward_speed=linear_speed,
            commanded_radians_per_second=angular_speed,
        )

    def crossing_entered(self, elapsed, crossing):
        horizontal, vertical = crossing["center_x"], crossing["center_y"]
        self.emit(
            elapsed,
            "crossing_entered",
            center_x=horizontal,
            center_y=vertical,
        )

    def crossing_exited(self, elapsed):
        self.emit(elapsed, "crossing_exited")
        self.resume_pending = self.confirmed_stop

    def observe_timing(self, sample):
        elapsed = sample["elapsed_seconds"]
        # 공백이 길어져도 같은 이벤트를 20 ms마다 반복하지 않는다.
        gap = observation_gap(self.previous_sample_seconds, sample)
        self.previous_sample_seconds = elapsed
        if gap and not self.gap_active:
            self.emit(event="observation_gap", **gap)
        elif not gap and self.gap_active:
            self.emit(elapsed, "observation_resumed")
        self.gap_active = bool(gap)

    def observe_pose(self, elapsed, sample):
        # 정지 명령과 실제 정지를 분리한다. 명령 전 수신한 자세로는 정지나 재출발을 확인하지 않는다.
        if not (self.stop_pending or self.resume_pending):
            return
        if elapsed - sample["pose_age_seconds"] <= self.command_seconds:
            return
        linear = sample["measured_linear_speed"]
        angular = sample["measured_angular_speed"]
        measured = {"measured_linear_speed": linear, "measured_angular_speed": angular}
        if self.stop_pending and linear == 0 and angular == 0:
            self.stop_pending = False
            self.confirmed_stop = True
            self.emit(elapsed, "stop_confirmed", **measured)
        if self.resume_pending and self.last_command and self.last_command[1] and linear != 0:
            self.resume_pending = False
            self.emit(elapsed, "resume_confirmed", **measured)

    def complete(self, elapsed, outcome):
        self.emit(elapsed, "run_completed", verdict=outcome)
