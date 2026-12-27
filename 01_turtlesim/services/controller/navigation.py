"""서빙 로봇의 실제 수신 자세를 이용해 다음 속도 명령을 계산한다."""

import math


class Navigator:
    def __init__(self, parameters, plan):
        self.parameters = parameters
        self.plan = plan
        self.index = 1
        self.finished_at = None

    def command(self, position, heading, elapsed):
        # 제자리에서 다음 지점을 바라본 뒤 전진한다. 목표에 가까워지면 속도를 낮춘다.
        path = self.plan["path"]
        while self.index < len(path) and math.dist(position, path[self.index]) <= 0.025:
            self.index += 1
        arriving = self.index == len(path)
        desired = math.radians(self.plan["heading"])
        if not arriving:
            target = path[self.index]
            distance = math.dist(position, target)
            desired = math.atan2(target[1] - position[1], target[0] - position[0])
        difference = (desired - heading + math.pi) % (2 * math.pi) - math.pi
        if abs(difference) > math.radians(1):
            rate = min(math.radians(self.parameters["angular_speed"]), abs(difference) * 8)
            return (
                "turn-left" if difference > 0 else "turn-right",
                0.0,
                math.copysign(rate, difference),
            )
        if arriving:
            if self.finished_at is None:
                self.finished_at = elapsed
            return "stop", 0.0, 0.0

        return "forward", min(self.parameters["linear_speed"], distance * 7), 0.0
