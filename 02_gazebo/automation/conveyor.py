"""컨베이어에서 이동 중인 부품을 집는다. 예측에는 카메라 관측만 사용한다."""
from math import dist, isfinite
from pathlib import Path
from statistics import mean

import xacro
from gz.msgs10.boolean_pb2 import Boolean
from gz.msgs10.double_pb2 import Double
from gz.msgs10.entity_factory_pb2 import EntityFactory

from automation.assessment import ObservationError, check_joints, check_motion
from automation.plan import GRIP_TIMING_LIMITS, GraspTarget, PART_CENTER, TRAVEL_CENTER, sequence
from automation.vision import assess_gripper, estimate_surface
from services.depth_reference import BASE_HEIGHT
from services.joints import HOME

BELT_HEIGHT = 20
START_X = 680
SPEED_TOLERANCE = 1.5
CONTACT_LIMIT = 3
# 손가락은 68mm에서 36mm까지 1.1초 동안 닫힌다. 40mm 부품에 처음 닿는 예상 시점이다.
# 양 끝의 속도·가속도가 0인 제어기 보간에서 닫힘 거리의 87.5%에 이르는 시간이다.
CONTACT_LEAD_SECONDS = 0.80
# 접근 1.8초 + 하강 1.6초 + 두 번의 안정화 각 0.3초 + 여유 0.2초.
APPROACH_SECONDS = 4.2
# 최대 보상에서도 요청 시각을 지키도록 4Hz 카메라의 다음 촬영 대기와 위치 추정 오차에
# 각각 한 프레임만큼 여유를 둔다. 동일 속력으로 비교할 때는 보상값과 무관하게 같은 기준을 쓴다.
TRACKING_RESERVE_SECONDS = APPROACH_SECONDS + CONTACT_LEAD_SECONDS + GRIP_TIMING_LIMITS[1] / 1000 + 2 * 0.25
BELT_TOPIC = "/model/conveyor/link/belt/track_cmd_vel"


class ConveyorFailure(Exception):
    """측정한 값이 허용 범위를 벗어났다. 표본 누락에 의한 미완료와 구분한다."""


def predict_arrival(observations, pick_x):
    """시간과 X좌표를 직선으로 근사한다. 픽셀 양자화 때문에 첫 장과 마지막 장만 쓰지 않는다."""
    if len(observations) < 5 or not all(isfinite(value) for pair in observations for value in pair):
        raise ObservationError("속도 추정에 필요한 카메라 표본 부족")
    times, positions = zip(*observations)
    if any(not 0 < later - earlier <= 0.75 for earlier, later in zip(times, times[1:])) or times[-1]-times[0] < 1.5:
        raise ObservationError("카메라 시각 역전, 표본 공백 또는 관측 구간 부족")
    center_time, center_x = mean(times), mean(positions)
    slope = sum((time-center_time)*(x-center_x) for time, x in observations) / sum(
        (time-center_time)**2 for time in times)
    if slope >= -0.1:
        raise ConveyorFailure("부품이 파지선으로 접근하지 않습니다")
    if positions[-1] <= pick_x:
        raise ObservationError("파지선 통과 · 접근 명령 차단")
    return -slope, center_time + (pick_x-center_x) / slope


def install_belt(cell, settings):
    """부품이 설치 영역에 있으면 겹치지 않도록 먼저 대기 위치로 옮긴다."""
    if "conveyor" in cell.scene_names():
        cell.conveyor_pending = True
        raise ObservationError("이전 컨베이어 발견 · 이번 회차 중단")
    cell.configure_part(settings)
    cell.set_model_pose(cell.part_name, 180, 330, PART_CENTER + 0.1)
    cell.observe_for(0.2)
    description = xacro.process_file(str(Path(__file__).resolve().parents[1] / "models/conveyor.sdf.xacro"),
                                     mappings={"center_y": str(settings.pick_y/1000),
                                               "pick_x": str(settings.pick_x/1000)})
    cell.conveyor_pending = True
    factory = EntityFactory(sdf=description.toxml(), allow_renaming=False)
    ok, response = cell.gazebo.request("/world/workcell/create/blocking", factory, EntityFactory, Boolean, 2000)
    if not ok or not response.data:
        raise ObservationError("컨베이어 설치 확인 실패")
    cell.wait_for_part("conveyor", True)
    publisher = cell.gazebo.advertise(BELT_TOPIC, Double)
    for _ in range(20):
        if publisher.has_connections():
            return publisher
        cell.observe_for(0.05)
    raise ObservationError("컨베이어 속도 제어기 연결 실패")


def track(cell, settings, start, details, report):
    """촬영 시각에 대응하는 Gazebo 부품 위치는 카메라 오차 검증에만 사용한다."""
    frames = []
    reference = start
    while len(frames) < 24:
        message, reference = cell.capture(reference, minimum_age=0.12 if frames else 0.25)
        surface = estimate_surface(message, support_height=BELT_HEIGHT)
        stamp = message.header.stamp
        timestamp = stamp.sec + stamp.nsec / 1e9
        x, y, top = map(float, surface.center)
        expected_top = (*reference.part[:2], reference.part[2] - BASE_HEIGHT + 30)
        error = dist((x, y, top), expected_top)
        frames.append((timestamp, x))
        details.update(sample_count=len(frames), first_seconds=frames[0][0], first_x_mm=frames[0][1],
                       last_seconds=timestamp, last_x_mm=x,
                       peak_camera_error_mm=max(error, details.get("peak_camera_error_mm", 0)))
        if error > 2 or abs(y-settings.pick_y) > 2 or min(surface.yaw, 180-surface.yaw) > 3:
            raise ConveyorFailure("이동 부품 위치 또는 방향 인식 오차 초과")
        # 접근과 하강에 쓸 시간을 남기면서 천천히 이동할 때는 관측 구간을 늘린다.
        span = timestamp - frames[0][0]
        near_pick_line = x - settings.pick_x <= settings.conveyor_speed * TRACKING_RESERVE_SECONDS
        if len(frames) >= 5 and span >= 1.5 and (span >= 5 or near_pick_line):
            break
    speed, arrival = predict_arrival(frames, settings.pick_x)
    # ① 부품이 도착할 때 손가락이 닿도록 닫힘 시간을 뺀다.
    # ② 지연 보상만큼 요청을 앞당긴다. ③ 요청 후 발생할 지연을 더해 제어기 전송 시각을 예측한다.
    nominal_close = arrival - CONTACT_LEAD_SECONDS
    planned_request = nominal_close - settings.grip_compensation_ms / 1000
    details.update(measured_speed_mm_s=speed, arrival_seconds=arrival,
                   planned_request_seconds=planned_request,
                   close_seconds=planned_request + settings.grip_delay_ms / 1000)
    report("이동 추적", reference, conveyor=details)
    if abs(speed-settings.conveyor_speed) > SPEED_TOLERANCE:
        raise ConveyorFailure("벨트 설정과 카메라 추정 속력 차이 1.5mm/s 초과")
    # 위의 촬영 종료 기준과 별도로 도착 예측값과 현재 물리 시각을 대조한다.
    if planned_request < cell.latest_frame().seconds + APPROACH_SECONDS:
        raise ObservationError("접근·하강 시간 부족 · 파지 명령 차단")
    # X는 작업대에 표시된 고정 파지선이다. Y와 높이, 방향은 실제 윗면에서 구한다.
    yaw = surface.yaw if surface.yaw <= 90 else surface.yaw-180
    return GraspTarget(settings.pick_x, y, BASE_HEIGHT + top - 15, yaw)


def wait_for_grip(cell, details, report):
    """보상한 시각에 파지를 요청하고, 설정한 지연 동안에도 벨트와 물리 시계는 계속 움직인다."""
    report("파지 시점 대기")
    wait = details["planned_request_seconds"] - cell.latest_frame().seconds
    if wait < 0:
        raise ObservationError("파지 요청 시점 경과 · 닫힘 명령 차단")
    if wait > 0:
        cell.observe_for(wait)
    details["request_seconds"] = cell.latest_frame().seconds
    # 지연과 보상이 같아도 요청 이후의 대기 구간을 생략하지 않는다.
    if details["delay_ms"]:
        report("파지 지연 대기")
        cell.observe_for(details["delay_ms"] / 1000)


def assess_contact(samples, details):
    """손가락 간격이 40.3mm 이하인 첫 표본을 접촉 시점으로 근사한다. 힘 센서 측정값은 없다."""
    contact = next((frame for frame in samples if frame.gap <= 40.3), None)
    if contact is None:
        return "손가락이 부품 폭까지 닫히지 않음"
    error = dist(contact.part[:2], contact.center[:2])
    details.update(contact_seconds=contact.seconds, contact_x_mm=contact.part[0],
                   contact_error_mm=error, timing_error_ms=(contact.seconds-details["arrival_seconds"])*1000,
                   movement_during_close_mm=samples[0].part[0]-contact.part[0])
    if details["movement_during_close_mm"] <= 1:
        return "파지 중 부품 이동 확인 실패"
    if error > CONTACT_LIMIT:
        return "접촉 시 중심 오차 3mm 초과"
    return None


def run_conveyor(cell, settings, report):
    """실패한 경우에도 벨트를 정지·제거한다. 시작 전에 자세 이상이 있으면 이동하지 않는다."""
    details = dict(speed_mm_s=settings.conveyor_speed, pick_x_mm=settings.pick_x,
                   delay_ms=settings.grip_delay_ms, compensation_ms=settings.grip_compensation_ms,
                   planned_offset_ms=settings.grip_delay_ms - settings.grip_compensation_ms)
    metrics = dict(conveyor=details)
    stage, failure, recovery_error = "컨베이어 준비", None, None
    result = "INCOMPLETE"
    publisher = None
    before = cell.command_count
    try:
        report(stage)
        if check_joints("준비", cell.joints, HOME, metrics):
            raise ObservationError("초기 자세 복귀 필요")
        publisher = install_belt(cell, settings)
        start = cell.prepare(settings, part_x=START_X, support_height=BELT_HEIGHT)
        if not publisher.publish(Double(data=-settings.conveyor_speed/1000)):
            raise ObservationError("벨트 구동 요청 실패")
        stage = "이동 추적"
        report(stage)
        grasp = track(cell, settings, start, details, report)
        steps = sequence(settings, grasp, TRAVEL_CENTER + BELT_HEIGHT)
        for stage, target, seconds in steps:
            if stage == "파지":
                wait_for_grip(cell, details, report)
            report(stage)
            if stage == "파지":
                # 제어기 명령 직전에 확인한 가장 최근 Gazebo 시각을 남긴다.
                details["command_seconds"] = cell.latest_frame().seconds
            samples = cell.move(target, seconds, holding=stage in ("상승", "이송", "배치"))
            reason = check_joints(stage, cell.joints, target, metrics)
            # 이동 물체에 정지 부품용 출발 위치 이탈 검사를 적용하지 않는다.
            if stage == "하강":
                reason = reason or assess_gripper(samples[-1], grasp, details)
            elif stage == "파지":
                if not publisher.publish(Double(data=0)):
                    raise ObservationError("벨트 정지 요청 실패")
                reason = reason or assess_contact(samples, details)
            if stage not in ("접근", "하강"):
                reason = reason or check_motion(stage, samples, settings, start.part[2], metrics)
            report(stage, samples[-1], reason, conveyor=details)
            if reason:
                failure = f"{stage} · {reason}"
                result = "FAIL"
                if stage == "파지" and abs(samples[-1].part[2]-start.part[2]) <= 2:
                    # 이동대에서 부품을 들어 올리기 전에만 손을 열고 원점으로 돌아간다.
                    for label, goal, duration in (("복구 해제", (*target[:6], 68), 1.1),
                                                  ("복구 후퇴", steps[0][1], 1.8), ("복구 복귀", HOME, 1.9)):
                        report(label)
                        last = cell.move(goal, duration)[-1]
                        report(label, last)
                        if check_joints(label, cell.joints, goal, metrics):
                            raise ObservationError("복구 자세 불일치")
                break
        else:
            result = "PASS"
        metrics["duration_s"] = cell.latest_frame().seconds - start.seconds
    except ConveyorFailure as error:
        failure = f"{stage} · {error}"
        result = "FAIL"
    except Exception as error:
        if failure:
            recovery_error = str(error)
        else:
            result = "INCOMPLETE"
            failure = f"{stage} · {error}"
    finally:
        if cell.conveyor_pending:
            try:
                if publisher is not None:
                    publisher.publish(Double(data=0))
                if not cell.remove_part("conveyor"):
                    raise ObservationError("컨베이어 제거 실패 · 작업대 재시작 필요")
                cell.wait_for_part("conveyor", False)
                cell.conveyor_pending = False
            except Exception as error:
                recovery_error = str(error)
                result = "INCOMPLETE"
    metrics["command_count"] = cell.command_count-before
    return dict(result=result, reason=failure, recovery_reason=recovery_error,
                metrics=metrics, stop=result != "PASS")
