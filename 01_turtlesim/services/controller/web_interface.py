"""명령 접수와 상태 조회만 담당한다. ROS 2 통신은 controller.py가 맡는다."""

import json
import math
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from queue import SimpleQueue
from threading import Lock, Thread
from uuid import uuid4

from crossing import choose_crossing, eligible_table_plans
from motion import ALLOWED_COMMANDS
from restaurant import check_layout, plan_for
from scenarios import parameters_for


def encode(value):
    return json.dumps(value, ensure_ascii=False, allow_nan=False, separators=(",", ":")).encode()


def dashboard_samples(samples, report):
    # 경로를 그릴 표본은 약 300개로 줄이되, 실제 좌표를 조회하는 시점은 건너뛰지 않는다.
    step = math.ceil(len(samples) / 300)
    if step <= 1:
        return samples
    required = {point.get("sample_seconds") for point in report.get("checkpoints", [])}
    stop = report.get("stopping") or {}
    required.update((stop.get("entry_seconds"), stop.get("collision_seconds")))
    # 응답 시간은 두 시각의 차이이므로 다시 더할 때 생기는 부동소수점 오차를 허용한다.
    stopped_at = None
    if stop.get("entry_seconds") is not None and stop.get("response_seconds") is not None:
        stopped_at = stop["entry_seconds"] + stop["response_seconds"]
    return [
        sample
        for index, sample in enumerate(samples)
        if index % step == 0
        or index == len(samples) - 1
        or sample["elapsed_seconds"] in required
        or (stopped_at is not None and abs(sample["elapsed_seconds"] - stopped_at) < 1e-8)
    ]


class ControlServer(ThreadingHTTPServer):
    daemon_threads = True

    def __init__(self, address=("0.0.0.0", 8080)):
        super().__init__(address, ControlRequestHandler)
        self.commands = SimpleQueue()
        self.snapshot = encode({"status": "waiting"})
        # 실행 중에는 두 번째 요청이 현재 주행을 초기화하지 못하도록 접수 시점부터 잠근다.
        self.lock = Lock()
        self.busy = False
        self.pending_reset = False
        self.ready = False
        self.manual_layout = None
        self.runs = ()

    def start(self):
        Thread(target=self.serve_forever, daemon=True).start()

    def update_snapshot(self, state):
        # 직렬화가 끝난 상태만 조회할 수 있다. 전체 표본 묶음은 별도 요청 시에만 전송한다.
        if state["status"] in ("completed", "stopped", "waiting") and state.get("samples"):
            # /runs에 있는 원본과 판정 결과는 그대로 두고 화면용 사본만 줄인다.
            state = {**state, "samples": dashboard_samples(state["samples"], state.get("report") or {})}
        body = encode(state)
        with self.lock:
            self.snapshot = body
            self.ready = state["status"] != "waiting" and state.get("pose_available", True)
            self.manual_layout = state.get("manual_layout") if state["status"] == "manual" else None
            # 접수 직후 이전 수동 주행의 상태가 늦게 도착해도 다음 요청을 받지 않는다.
            # 제어 노드가 초기화를 시작한 뒤부터는 실제 주행 상태를 따른다.
            if state["status"] in ("resetting", "automatic"):
                self.pending_reset = False
            self.busy = self.pending_reset or state["status"] in ("resetting", "automatic")


class ControlRequestHandler(BaseHTTPRequestHandler):
    def log_message(self, *arguments):
        if len(arguments) > 1 and str(arguments[1]).startswith(("4", "5")):
            super().log_message(*arguments)

    def respond(self, body, status=200):
        self.send_response(status)
        self.send_header("Content-Type", "application/json; charset=utf-8")
        self.send_header("Content-Length", str(len(body)))
        self.end_headers()
        self.wfile.write(body)

    def do_GET(self):
        if self.path == "/state":
            self.respond(self.server.snapshot)
        elif self.path == "/runs":
            # 완료된 회차의 원본은 내보내기 또는 터미널 재검증에만 사용한다.
            self.respond(encode({"runs": self.server.runs}))
        else:
            self.send_error(404)

    def do_POST(self):
        if (
            self.headers.get("Host") not in ("localhost:8766", "127.0.0.1:8766")
            or self.headers.get("X-Lab") != "motion"
        ):
            return self.send_error(403)
        command = self.path.removeprefix("/commands/")
        if self.path != "/plan" and (
            not self.path.startswith("/commands/") or command not in ALLOWED_COMMANDS
        ):
            return self.respond(encode({"error": "알 수 없는 명령입니다."}), 400)
        movement = command not in ("run", "stop", "reset", "/plan")
        try:
            size = int(self.headers.get("Content-Length", 0))
            if not 0 <= size <= 4096 or (size and command == "stop"):
                raise ValueError("요청 크기 또는 명령의 입력 조건을 확인하세요.")
            options = json.loads(self.rfile.read(size)) if size else {}
            parameters = None
            plans = []
            if command in ("run", "/plan"):
                parameters = parameters_for(options)
                # 무거운 경로 탐색은 제어 주기가 아닌 요청 처리 스레드에서 한 번만 한다.
                # 미리보기는 후보 수만 알려 주고 실제 목적지는 회차 시작 시 선택한다.
                if parameters.get("random_table"):
                    plans = eligible_table_plans(parameters)
                    preview = {"eligible_count": len(plans)}
                else:
                    preview = plan_for(parameters)
                    plans = [preview]
                    if parameters.get("obstacle"):
                        crossing = choose_crossing(parameters, plan=preview)
                        if command == "/plan":
                            preview["crossing_seconds"] = crossing["duration_seconds"]
                if command == "/plan":
                    return self.respond(encode(preview))
            elif (command == "reset" or movement) and size:
                parameters = check_layout(options)
        except (ValueError, TypeError, OverflowError, RecursionError) as error:
            return self.respond(encode({"error": str(error)}), 400)

        # 접수 번호로 브라우저와 터미널이 다른 실행 결과를 가져오는 일을 막는다.
        identifier = uuid4().hex if command == "run" else None
        with self.server.lock:
            if not self.server.ready and command != "stop":
                status, body = 503, {"error": "시뮬레이터 연결을 기다려 주세요."}
            elif self.server.busy and command != "stop":
                status, body = 409, {"error": "진행 중인 실험을 먼저 정지하세요."}
            elif movement and (
                self.server.manual_layout is None
                or (parameters is not None and parameters != self.server.manual_layout)
            ):
                # 제어기 재시작이나 다른 탭의 배치 변경 직후 도착한 이동 명령도 거절한다.
                status, body = 409, {"error": "수동 주행 전에 현재 매장 배치로 위치를 초기화하세요."}
            else:
                if command in ("run", "reset"):
                    self.server.pending_reset = True
                    self.server.busy = True
                self.server.commands.put((command, time.monotonic(), parameters, identifier, plans))
                status, body = 202, {"accepted": True, "experiment_id": identifier}
        self.respond(encode(body), status)
