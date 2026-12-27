"""명령 접수와 상태 조회만 담당한다. ROS 2 통신은 controller.py가 맡는다."""

import json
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
        self.runs = ()

    def start(self):
        Thread(target=self.serve_forever, daemon=True).start()

    def update_snapshot(self, state):
        # 직렬화가 끝난 상태만 조회할 수 있다. 전체 표본 묶음은 별도 요청 시에만 전송한다.
        body = encode(state)
        with self.lock:
            self.snapshot = body
            self.ready = state["status"] != "waiting"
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
        try:
            size = int(self.headers.get("Content-Length", 0))
            if not 0 <= size <= 4096 or (size and command not in ("run", "reset", "/plan")):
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
            elif command == "reset" and size:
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
            else:
                if command in ("run", "reset"):
                    self.server.pending_reset = True
                    self.server.busy = True
                self.server.commands.put((command, time.monotonic(), parameters, identifier, plans))
                status, body = 202, {"accepted": True, "experiment_id": identifier}
        self.respond(encode(body), status)
