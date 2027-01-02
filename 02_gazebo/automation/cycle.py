"""한 회차의 초기화, 이송, 판정, 복귀. 첫 실패와 복귀 중단 사유를 따로 남긴다."""
from math import dist

from automation.assessment import ObservationError, check_joints, check_motion
from automation.plan import GRASP_CENTER, PART_CENTER, TRAVEL_CENTER, sequence, vertical_pose
from automation.vision import assess_camera, assess_gripper, camera_target, estimate_surface
from services.joints import HOME


def recover(workcell, settings, stage, frame, metrics, report, grasp=None):
    """실패한 단계에서 관측한 부품 위치에 따라 복귀한다. 불확실하면 다음 명령을 보내지 않는다."""
    def move(label, target, seconds, holding=False):
        report(label)
        try:
            last = workcell.move(target, seconds, holding=holding)[-1]
            check = "배치" if holding else "복귀" if target == HOME else label
            reason = check_joints(check, workcell.joints, target, metrics)
            report(label, last, reason)
            if reason:
                raise ObservationError(reason)
            return last
        except Exception as error:
            raise ObservationError(f"{label} · {error}") from error

    source = (grasp.x, grasp.y) if grasp else (settings.pick_x, settings.pick_y)
    yaw = grasp.yaw if grasp else 0
    location = (source if stage in ("접근", "하강", "파지", "상승")
                else (settings.place_x, settings.place_y))
    # 이송 중 부품이 조금 밀려도 손가락 사이에 남을 수 있다. 작업대 위에서만 놓는다.
    if frame.part[2] > PART_CENTER + 5:
        if (stage not in ("상승", "이송", "배치") or dist(frame.center[:2], location) > 3
                or dist(frame.center[:2], frame.part[:2]) > 15
                or abs(frame.center[2] - frame.part[2] - 15) > 15):
            raise ObservationError("부품 지지 상태 불명확 · 자동 해제 중단")
        # 미끄러진 높이도 반영해 부품 바닥이 상판에서 약 3mm 떨어지게 한다.
        height = max(GRASP_CENTER, frame.center[2] - frame.part[2] + PART_CENTER + 3)
        target = vertical_pose(*location, height, settings.grip_width, yaw)
        frame = move("복구 하강", target, 1.8, holding=True)
        if abs(frame.part[2] - PART_CENTER) > 5:
            raise ObservationError("작업대 높이 미도달 · 자동 해제 중단")

    if stage in ("하강", "파지", "상승", "이송", "배치", "해제"):
        move("복구 해제", (*workcell.joints[:6], 68), 1.2)
        move("복구 후퇴", vertical_pose(*location, TRAVEL_CENTER, 80, yaw), 1.8)
    move("복구 복귀", HOME, 2.0)


def run_cycle(workcell, settings, report):
    metrics = {}
    stage = "준비"
    failure = None
    try:
        grasp = None
        # 지정 좌표 모드는 준비 동작 전에 계획을 검증할 수 있다.
        if not settings.vision_guided:
            steps = sequence(settings)
        report(stage)
        # 수동 조작으로 자세가 바뀌어 있어도 초기 자세를 확인한 후에만 부품을 놓는다.
        if check_joints("준비", workcell.joints, HOME, metrics):
            # 복구가 중단된 직후 다시 실행해도 공중에 남은 부품을 홈 동작으로 놓치지 않는다.
            if workcell.latest_frame().part[2] > PART_CENTER + 5:
                raise ObservationError("부품이 들려 있어 자동 복귀 중단 · 작업대 초기화 필요")
            workcell.move(HOME, 3.5)
        if check_joints("준비", workcell.joints, HOME, metrics):
            raise ObservationError("초기 자세 복귀 필요")
        start = workcell.prepare(settings)
        if settings.vision_guided:
            stage = "카메라 인식"
            report(stage)
            message, reference = workcell.capture(start)
            surface = estimate_surface(message)
            grasp = camera_target(surface)
            vision, reason = assess_camera(message, surface, reference, grasp)
            metrics["vision"] = vision
            report(stage, reference, reason, vision=vision)
            if reason:
                # QA 판정이 실패하면 접근 전에 종료한다. 입력 좌표로 대체해 계속하지 않는다.
                return dict(result="FAIL", reason=f"{stage} · {reason}", recovery_reason=None,
                            metrics=metrics, stop=False)
            steps = sequence(settings, grasp)

        for stage, target, duration in steps:
            report(stage)
            samples = workcell.move(target, duration, holding=stage in ("상승", "이송", "배치"))
            reason = check_motion(stage, samples, settings, start.part[2], metrics)
            reason = reason or check_joints(stage, workcell.joints, target, metrics)
            if grasp and stage == "하강":
                control_error = assess_gripper(samples[-1], grasp, metrics["vision"])
                reason = reason or control_error
                report(stage, samples[-1], reason, vision=metrics["vision"])
            else:
                report(stage, samples[-1], reason)
            if reason:
                failure = f"{stage} · {reason}"
                if stage != "복귀":
                    recover(workcell, settings, stage, samples[-1], metrics, report, grasp)
                break
        metrics["duration_s"] = workcell.latest_frame().seconds - start.seconds
        home_error = check_joints("복귀", workcell.joints, HOME, metrics)
        return dict(result="FAIL" if failure or home_error else "PASS", reason=failure or home_error,
                    recovery_reason=home_error if failure else None, metrics=metrics, stop=bool(home_error))
    except Exception as error:
        # 한 회차의 계획·관측 오류가 결과 전송과 러너 자체를 중단시키지 않게 한다.
        detail = str(error) or type(error).__name__
        return dict(result="FAIL" if failure else "INCOMPLETE", reason=failure or f"{stage} · {detail}",
                    recovery_reason=detail if failure else None, metrics=metrics, stop=True)
