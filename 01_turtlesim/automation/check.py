"""저장된 주행 결과를 독립적으로 검증하거나 로컬 시뮬레이터에서 새 실험을 실행한다."""

import argparse
import json
import math
import sys
import time
from pathlib import Path
from urllib.error import HTTPError
from urllib.request import Request, urlopen

from evaluation import evaluate_run, expected_checkpoints, summarize, verdict
from scenarios import FIELDS, SCENARIOS, parameters_for

# 별도 경로 없이 실행하면 저장된 대표 기록만 읽는다. 이 경우 Docker를 시작하지 않아도 된다.
RECORDING_PATH = Path(__file__).resolve().parent / "fixtures" / "run.json"
DASHBOARD_ADDRESS = "http://127.0.0.1:8766"


def fetch(path, parameters=None):
    body = None if parameters is None else json.dumps(parameters).encode()
    request = Request(
        DASHBOARD_ADDRESS + path,
        data=body,
        headers={"X-Lab": "motion", "Content-Type": "application/json"},
    )
    with urlopen(request, timeout=5) as response:
        return json.load(response)


def capture_runs(parameters):
    # 반복은 제어 노드가 수행한다. 터미널은 자신이 시작한 실험의 완료 여부만 확인한다.
    identifier = fetch("/commands/run", parameters)["experiment_id"]
    duration = (
        120
        if parameters["scenario"] == "delivery"
        else expected_checkpoints(parameters)[-1].elapsed_seconds
    )
    # 보행자가 이동하는 동안 고정 경로의 주행 시간은 일시 정지한다.
    if parameters.get("obstacle"):
        duration += 12
    deadline = time.monotonic() + (duration + 5) * parameters["repetitions"]
    acknowledged = False
    while time.monotonic() < deadline:
        time.sleep(0.25)
        state = fetch("/state")
        if state.get("experiment_id") != identifier:
            if acknowledged:
                raise RuntimeError("실험이 중단되었거나 다른 실행으로 변경되었습니다.")
            continue
        acknowledged = True
        if state["status"] in ("stopped", "waiting"):
            raise RuntimeError(state.get("error", "사용자가 실험을 중단했습니다."))
        if state["status"] == "completed":
            runs = fetch("/runs")["runs"]
            if len(runs) != parameters["repetitions"] or any(
                run["experiment_id"] != identifier for run in runs
            ):
                raise RuntimeError("요청한 실험의 전체 기록을 받지 못했습니다.")
            return runs
    raise RuntimeError("실험 완료 응답 시간이 초과되었습니다. 대시보드에서 상태를 확인하세요.")


def reports_agree(saved, recalculated):
    """판정은 정확히 일치해야 한다. 운영체제별 거리 계산의 끝자리 차이만 허용한다."""
    # 예를 들어 두 환경에서 거리 계산 결과가 마지막 소수 자릿수에만 차이가 날 수 있다.
    # 통과 기준에는 이 허용치를 적용하지 않는다. PASS와 FAIL은 반드시 구별한다.
    if type(saved) is float and type(recalculated) is float:
        return math.isclose(saved, recalculated, rel_tol=1e-14, abs_tol=1e-14)
    # 보고서 항목 이름이 동일한지 확인한 뒤 각 항목 안의 값까지 내려가며 비교한다.
    if isinstance(saved, dict) and isinstance(recalculated, dict):
        return saved.keys() == recalculated.keys() and all(
            reports_agree(saved[key], recalculated[key]) for key in saved
        )
    # 검사 지점의 개수와 순서도 일치해야 한다. 일부 누락된 보고서가 통과하지 못하게 한다.
    if isinstance(saved, list) and isinstance(recalculated, list):
        return len(saved) == len(recalculated) and all(
            reports_agree(original, current) for original, current in zip(saved, recalculated)
        )
    if isinstance(saved, bool) or isinstance(recalculated, bool):
        return saved is recalculated
    return saved == recalculated


def verify_recordings(runs):
    # 누락된 회차나 변경된 결과가 정상 실험으로 집계되지 않도록 독립적으로 재계산한다.
    if not isinstance(runs, list) or not runs or not isinstance(runs[0], dict):
        raise ValueError("검증할 주행 기록이 없습니다.")
    parameters = parameters_for(runs[0].get("parameters", {}))
    if len(runs) != parameters["repetitions"]:
        raise ValueError("반복 횟수와 기록 수가 다릅니다.")
    reports = []
    for iteration, recording in enumerate(runs, 1):
        if (
            not isinstance(recording, dict)
            or recording.get("iteration", 1) != iteration
            or recording.get("experiment_id") != runs[0].get("experiment_id")
            or parameters_for(recording.get("parameters", {})) != parameters
        ):
            raise ValueError("회차 순서 또는 실행 조건이 다릅니다.")
        report = evaluate_run(recording)
        if not reports_agree(recording.get("report"), report):
            raise ValueError(f"{iteration}회차 저장 판정과 재계산 결과가 다릅니다.")
        reports.append(report)
    return reports


def print_results(reports):
    for index, report in enumerate(reports, 1):
        destination = f" · {report['table_number']}번 테이블" if "table_number" in report else ""
        print(f"[{index}/{len(reports)}] {verdict(report)}{destination}")
        if gap := report.get("observation_gap"):
            print(
                f"  {gap['elapsed_seconds']:.3f}초 관측 공백 · 마지막 자세 수신 후 "
                f"{gap['pose_age_seconds'] * 1000:.1f} ms · 표본 간격 "
                f"{gap['sample_interval_seconds'] * 1000:.1f} ms · 한도 {gap['limit_seconds'] * 1000:g} ms"
            )
        for point in report["checkpoints"]:
            if point["verdict"] == "INCOMPLETE":
                print(" ", point["name"], "INCOMPLETE  유효한 표본 부족")
            else:
                print(
                    f"  {point['name']} {point['verdict']}  위치 오차 {point['position_error']:.4f} m, "
                    f"방향 오차 {point['heading_error_degrees']:.2f}°"
                )
        if "safety" in report:
            safety = report["safety"]
            print("  매장 주행", safety["verdict"], safety["collision"] or safety["guard"] or "")
        for field, speed in report["speeds"].items():
            label = "선속도" if field == "linear_speed" else "각속도"
            average = speed["measured_mean"]
            value = average if average is not None else speed["measured_peak"]
            metric = "실측 평균" if average is not None else "실측 최대"
            measured = "미확인" if value is None else f"{value:.3f}"
            print(
                f"  {label} {speed['verdict']}  설정 {speed['expected']} · 명령 최대 {speed['commanded_peak']:.3f} · {metric} {measured} {speed['unit']}"
            )
        if "stopping" in report:
            result = report["stopping"]
            response = result["response_seconds"]
            clearance = (
                "미확인"
                if result["minimum_clearance"] is None
                else f"{result['minimum_clearance']:.3f} m"
            )
            duration = "미확인" if response is None else f"{response * 1000:.1f} ms"
            distance = (
                "미확인" if result["stop_distance"] is None else f"{result['stop_distance']:.3f} m"
            )
            print(
                f"  정지 반응 {duration} · 정지 시 남은 거리 {distance} · 최소 간격 {clearance} · {result['reason']}"
            )
    summary = summarize(reports)
    counts = summary["counts"]
    print(
        f"통과 {counts['PASS']} · 실패 {counts['FAIL']} · 보류 {counts['INCOMPLETE']} "
        f"· 통과율 {summary['pass_rate']:.1%}"
    )
    for key, label in [("position_error", "위치(m)"), ("heading_error_degrees", "방향(°)")]:
        values = summary[key]
        if values:
            print(
                f"회차별 최대 {label} 오차  평균 {values['mean']:.4f} · 최대 {values['maximum']:.4f} "
                f"· 표준편차 {values['standard_deviation']:.4f} · 95백분위 {values['percentile_95']:.4f}"
            )
    if counts["FAIL"]:
        return 1
    return 2 if counts["INCOMPLETE"] else 0


class VerificationParser(argparse.ArgumentParser):
    def error(self, message):
        # 2는 주행은 끝났지만 측정 근거가 부족한 경우에만 사용한다.
        self.print_usage(sys.stderr)
        self.exit(3, f"{self.prog}: 오류: {message}\n")


def main():
    parser = VerificationParser(description=__doc__)
    source = parser.add_mutually_exclusive_group()
    source.add_argument("--recording", type=Path, help="저장된 한 회 또는 반복 실험 파일")
    source.add_argument("--live", action="store_true", help="초기화 후 자동 주행")
    parser.add_argument("--scenario", choices=SCENARIOS, help="기본값은 delivery")
    parser.add_argument(
        "--obstacle", action="store_true", default=None, help="무작위 보행자 횡단과 정지·재출발 검증"
    )
    parser.add_argument(
        "--random-table", action="store_true", default=None, help="회차마다 서빙 테이블 자동 선택"
    )
    for field, rules in FIELDS.items():
        parser.add_argument(
            "--" + field.replace("_", "-"),
            type=int if field == "repetitions" else float,
            help=f"{rules['name']} {rules['min']}~{rules['max']}{rules['unit']}",
        )
    parser.add_argument("--layout", type=Path, help="가로, 세로, 테이블 좌표가 담긴 매장 JSON 파일")
    destinations = parser.add_mutually_exclusive_group()
    destinations.add_argument("--output", type=Path, help="모든 회차를 새 파일에 저장")
    destinations.add_argument(
        "--save", action="store_true", help="기본 경로 1회로 automation/fixtures/run.json 교체"
    )
    options = parser.parse_args()
    supplied = {
        name: value
        for name, value in vars(options).items()
        if name in [*FIELDS, "scenario", "obstacle", "random_table"] and value is not None
    }
    if not options.live and (supplied or options.output or options.save or options.layout):
        parser.error("조건 설정과 저장은 --live와 함께 사용하세요.")
    try:
        if options.live:
            supplied.setdefault("scenario", "delivery")
            if options.layout:
                supplied["layout"] = json.loads(options.layout.read_text(encoding="utf-8"))
            parameters = parameters_for(supplied)
            if options.save and parameters != parameters_for({"scenario": "delivery"}):
                parser.error("기본 경로 외에는 --output 파일명을 사용하세요.")
            if options.output and (options.output.exists() or not options.output.parent.is_dir()):
                parser.error("기존 폴더 안에 새 파일명을 지정하세요.")
            runs = capture_runs(parameters)
        else:
            data = json.loads((options.recording or RECORDING_PATH).read_text(encoding="utf-8"))
            if not isinstance(data, dict):
                raise ValueError("주행 기록은 한 회차 또는 runs 항목을 가진 JSON 객체여야 합니다.")
            runs = data.get("runs", [data])
        reports = verify_recordings(runs)
        if options.output:
            with options.output.open("x", encoding="utf-8") as output:
                json.dump({"runs": runs}, output, ensure_ascii=False, indent=2)
        elif options.save and all(verdict(report) == "PASS" for report in reports):
            RECORDING_PATH.write_text(
                json.dumps(runs[0], ensure_ascii=False, indent=2) + "\n", encoding="utf-8"
            )
        elif options.save:
            print("통과한 주행만 기본 예시로 저장합니다. 기존 파일을 유지했습니다.", file=sys.stderr)
        return print_results(reports)
    except HTTPError as error:
        parser.error(f"웹 요청 오류 {error.code}. 시뮬레이터와 진행 중인 실험을 확인하세요.")
    except (ValueError, TypeError, RuntimeError, KeyError, OSError, OverflowError) as error:
        parser.error(str(error))


if __name__ == "__main__":
    raise SystemExit(main())
