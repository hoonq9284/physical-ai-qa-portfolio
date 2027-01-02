"""화면 없이도 동일한 시험을 요청하고 단계별 원본 결과를 터미널에서 확인한다."""
import argparse
import json
import time
from dataclasses import asdict
from uuid import uuid4

import rclpy
from std_msgs.msg import String

from automation.plan import Settings


def run(node, settings):
    token = uuid4().hex
    publisher = node.create_publisher(String, "/workcell/start", 1)
    results = []
    finished = False
    last_update = time.monotonic()
    ready = False

    def receive(message):
        nonlocal ready, finished, last_update
        data = json.loads(message.data)
        if data["event"] == "state":
            ready = data["ready"]
        if data.get("token") != token:
            return
        last_update = time.monotonic()
        if data["event"] != "state":
            print(message.data, flush=True)
        if data["event"] == "result":
            results.append(data["result"])
        if data["event"] in ("end", "rejected"):
            finished = True

    node.create_subscription(String, "/workcell/events", receive, 20)
    while not ready or not publisher.get_subscription_count():
        if time.monotonic() - last_update > 12:
            raise TimeoutError("simulator 실행과 관절 상태를 확인하세요")
        rclpy.spin_once(node, timeout_sec=0.1)
    publisher.publish(String(data=json.dumps({"token": token, "settings": asdict(settings)})))
    last_update = time.monotonic()
    while not finished:
        if time.monotonic() - last_update > 12:
            raise TimeoutError("진행 상태가 12초 동안 수신되지 않았습니다")
        rclpy.spin_once(node, timeout_sec=0.1)
    if "FAIL" in results:
        return 1
    if "BLOCKED" in results:
        return 3
    return 0 if results == ["PASS"] * settings.repeats else 2


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description="제조 작업대 자동 이송 검증 (위치·폭 mm, 질량 g, 이송 시간 초)")
    conveyor_help = {
        "conveyor_speed": "벨트 속력 10~20mm/s, 0이면 정지 부품 모드",
        "grip_delay_ms": "파지 요청부터 닫힘 명령까지 추가로 기다릴 시간 (0~500ms)",
        "grip_compensation_ms": "파지 요청을 미리 앞당길 시간 (0~500ms)",
    }
    for key, value in asdict(Settings()).items():
        flag = "--" + key.replace("_", "-")
        if isinstance(value, bool):
            parser.add_argument(flag, action="store_true", help="출발 위치에 놓은 부품을 점군으로 찾아 파지")
        else:
            parser.add_argument(flag, type=type(value), default=value, help=conveyor_help.get(key))
    try:
        settings = Settings(**vars(parser.parse_args()))
        rclpy.init(args=[])
        raise SystemExit(run(rclpy.create_node("workcell_client"), settings))
    except (ValueError, TimeoutError) as error:
        parser.error(str(error))
