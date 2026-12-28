"""한 회차의 초기화, 이송, 판정, 복귀. 실패한 단계와 측정값을 호출자에게 돌려준다."""
from automation.assessment import ObservationError, check_joints, check_motion
from automation.plan import sequence, vertical_pose, TRAVEL_CENTER
from services.joints import HOME


def run_cycle(workcell, settings, report):
    steps = sequence(settings)
    metrics = {}
    stage = "준비"
    start = None
    failure = None
    try:
        report(stage)
        # 수동 조작으로 자세가 바뀌어 있어도 초기 자세를 확인한 후에만 부품을 놓는다.
        if check_joints("준비", workcell.joints, HOME, metrics):
            workcell.move(HOME, 3.5)
        if check_joints("준비", workcell.joints, HOME, metrics):
            raise ObservationError("초기 자세 복귀 필요")
        start = workcell.prepare(settings)

        for stage, target, duration in steps:
            report(stage)
            samples = workcell.move(target, duration, holding=stage in ("상승", "이송", "배치"))
            reason = check_motion(stage, samples, settings, start.part[2], metrics)
            reason = reason or check_joints(stage, workcell.joints, target, metrics)
            report(stage, samples[-1], reason)
            if reason:
                failure = f"{stage} · {reason}"
                # 파지 실패 후 다음 위치로 이동하거나 떨어진 부품 위에 다시 내려가지 않는다.
                if stage != "복귀":
                    report("실패 후 복귀")
                    workcell.move((*target[:6], 68), 1.2)
                    if stage in ("하강", "파지", "배치", "해제"):
                        location = ((settings.pick_x, settings.pick_y) if stage in ("하강", "파지")
                                    else (settings.place_x, settings.place_y))
                        workcell.move(vertical_pose(*location, TRAVEL_CENTER, 80), 1.8)
                    workcell.move(HOME, 2.0)
                break
        metrics["duration_s"] = workcell.latest_frame().seconds - start.seconds
        home_error = check_joints("복귀", workcell.joints, HOME, metrics)
        return dict(result="FAIL" if failure or home_error else "PASS", reason=failure or home_error,
                    metrics=metrics, stop=bool(home_error))
    except ObservationError as error:
        # 결과가 불명확할 때는 추가 명령과 다음 회차를 중단한다.
        return dict(result="FAIL" if failure else "INCOMPLETE", reason=failure or f"{stage} · {error}",
                    metrics=metrics, stop=True)
