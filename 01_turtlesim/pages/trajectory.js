import { floorDrawing } from "./restaurant.js";
// 경로와 검사 시점은 실행 조건으로 미리 그린다. 실제 판정은 제어 노드가 돌려준 결과를 사용한다.
const element = (name) => document.getElementById(name);
const originX = 360,
  originY = 172;
let scale, layout, selectedTable;
const screenX = (value) => originX + value * scale;
const screenY = (value) => originY - value * scale;

// 출발점은 항상 (0, 0)이다. 전진·후진은 기호가 반대이고, 우회전은 음의 각도다.
const readable = (number) => Number(number.toFixed(3));

function targetsFor(parameters, plan) {
  if (parameters.scenario === "delivery")
    return [["서빙", ...(plan?.path?.at(-1) ?? [parameters.target_x, parameters.target_y]), plan?.heading ?? 0, 120]];
  const { scenario, distance, angle, linear_speed: speed, angular_speed: turningRate } = parameters;
  // 각 행은 단계, 목표 X, 목표 Y, 방향(도), 출발 후 경과 시간(초) 순서다.
  if (scenario === "arc") {
    const radius = speed / ((turningRate * Math.PI) / 180);
    const sweep = parameters.arc_angle;
    const turned = Math.abs(sweep) / turningRate;
    const point = (name, heading, seconds) => {
      const radians = (Math.abs(heading) * Math.PI) / 180;
      return [
        name,
        radius * Math.sin(radians),
        Math.sign(heading) * radius * (1 - Math.cos(radians)),
        heading,
        seconds,
      ];
    };
    return [
      point("중간", sweep / 2, turned / 2),
      point("도착", sweep, turned),
      point("정지", sweep, turned + 0.5),
    ];
  }
  if (scenario === "stop") return [["정지 유지", 0, 0, 0, 1]];
  if (angle) {
    const heading = scenario === "left" ? angle : -angle;
    const turned = angle / turningRate;
    return [
      ["회전", 0, 0, heading, turned],
      ["정지", 0, 0, heading, turned + 0.5],
    ];
  }
  const moved = Math.abs(distance) / speed;
  if (scenario === "route" && parameters.target_y !== 0) {
    const vertical = parameters.target_y;
    const heading = vertical > 0 ? 90 : -90;
    const turned = moved + 90 / turningRate;
    return [
      ...(distance ? [[distance > 0 ? "직진" : "후진", distance, 0, 0, moved]] : []),
      ["회전", distance, 0, heading, turned],
      ["도착", distance, vertical, heading, turned + Math.abs(vertical) / speed + 0.5],
    ];
  }
  const horizontal = scenario === "backward" ? -distance : distance;
  return [
    ["이동", horizontal, 0, 0, moved],
    ["정지", horizontal, 0, 0, moved + 0.5],
  ];
}

function coordinateGrid() {
  // 브라우저 좌표에서 위로 갈수록 숫자가 작아지므로 세로축만 뒤집는다.
  // 가로와 세로에 같은 배율을 사용한다. 창이 넓어져도 테이블의 비율을 유지한다.
  const map = element("map");
  // 로그 패널을 늘려도 매장 외벽과 축 눈금이 잘리지 않도록 같은 비율로 맞춘다.
  const aspect = map.clientWidth / (map.clientHeight || 344) || 1;
  const width = Math.max(310, layout.width * scale + 68, 344 * aspect);
  const height = width / aspect;
  const left = originX - width / 2,
    top = originY - height / 2;
  map.setAttribute("viewBox", `${left} ${top} ${width} ${height}`);
  const { floor, tables } = floorDrawing(layout, scale, selectedTable);
  const center = `translate(${originX} ${originY})`;
  element("grid").innerHTML = `<g transform="${center}">${floor}</g>`;
  element("tables").innerHTML = `<g transform="${center}">${tables}</g>`;
}

new ResizeObserver(() => {
  if (scale) coordinateGrid();
}).observe(element("map"));

export function drawPlan(parameters, restaurant, plan) {
  layout = restaurant;
  selectedTable = (plan?.table_number ?? 0) - 1;
  const noTarget = !parameters || (parameters.random_table && !plan?.path);
  const [, horizontal, vertical, heading] = noTarget ? ["", 0, 0, 0] : targetsFor(parameters, plan).at(-1);
  // 목표 선택 후에도 원점을 움직이지 않는다. SVG 화면 좌표와 입력 좌표가 계속 일치한다.
  const arc = parameters?.scenario === "arc";
  scale = Math.min(450 / layout.width, 295 / layout.height);
  coordinateGrid();
  element("goal-key").hidden = noTarget;
  const picking =
    !noTarget && ["delivery", "route", "forward", "backward", "arc"].includes(parameters.scenario);
  element("map").classList.toggle("serving", parameters?.scenario === "delivery");
  element("pointer").replaceChildren();
  let target = "";
  const lineStyle = 'fill="none" stroke="#db751b" stroke-dasharray="6 4" stroke-width="3"';
  if (picking) {
    const endX = screenX(horizontal),
      endY = screenY(vertical);
    const radius = (parameters.linear_speed * scale) / ((parameters.angular_speed * Math.PI) / 180);
    const path =
      parameters.scenario === "delivery"
        ? (plan?.path
            .slice(1)
            .map(([x, y]) => `L${screenX(x)} ${screenY(y)}`)
            .join("") ?? "")
        : arc
          ? `A${radius} ${radius} 0 0 ${heading < 0 ? 1 : 0} ${endX} ${endY}`
          : `H${endX}V${endY}`;
    target = `<path ${lineStyle} d="M${originX} ${originY}${path}"/>
    <circle cx="${endX}" cy="${endY}" r="6" fill="white" stroke="#db751b" stroke-width="3"/>
`;
  } else if (heading) {
    // 제자리 회전의 위치는 변하지 않는다. 원호와 화살표로 목표 방향을 보여 준다.
    const radians = (heading * Math.PI) / 180;
    const endX = originX + 106 * Math.cos(radians),
      endY = originY - 106 * Math.sin(radians);
    target = `<path ${lineStyle} marker-end="url(#arrow)" d="M466 172A106 106 0 0 ${heading < 0 ? 1 : 0} ${endX} ${endY}"/>
    <path ${lineStyle} d="M360 172L${endX} ${endY}"/>
    <text x="${endX}" y="${endY + (heading > 0 ? -19 : 31)}" text-anchor="middle">목표 ${heading}°</text>`;
  } else if (!noTarget) {
    target =
      '<circle cx="360" cy="172" r="35" ' +
      lineStyle +
      '/><text x="360" y="115" text-anchor="middle">정지 유지</text>';
  }
  element("target").innerHTML = target;
  drawTrajectory([]);
}

// 브라우저 확대율이나 SVG 여백이 달라져도 같은 격자를 선택하도록 역변환한다.
export function mapPosition(event) {
  const point = new DOMPoint(event.clientX, event.clientY).matrixTransform(
    element("map").getScreenCTM().inverse(),
  );
  const snap = (number) => Math.round(number * 10) / 10;
  return { x: snap((point.x - originX) / scale), y: snap((originY - point.y) / scale) };
}

export function showPointer(position) {
  element("pointer").innerHTML = position
    ? `<circle cx="${screenX(position.x)}" cy="${screenY(position.y)}" r="8" stroke="#047e75" fill="#047e7520" stroke-width="2"/>`
    : "";
}

// 횡단 지점은 고정돼 있지만 보행자는 계속 이동한다. 로봇이 멈춘 순간의
// 중심 좌표를 보존해야 재출발한 뒤에도 같은 거리를 지도에서 확인할 수 있다.
function drawStopDistance(samples, crossing, stopping) {
  const guide = element("distance-guide");
  const description = element("distance-description");
  guide.replaceChildren();
  description.textContent = "";
  if (!crossing || (stopping && stopping.stop_distance == null)) return;

  // 실행 중에는 화면으로 받은 첫 정지 표본을 사용한다. 종료 후에는 전체 표본 중
  // 판정에 사용한 시각을 찾아 화면의 간격과 검증 결과가 일치하도록 한다.
  const stop = stopping
    ? samples.find(
        (item) =>
          Math.abs(item.elapsed_seconds - stopping.entry_seconds - stopping.response_seconds) < 1e-8,
      )
    : samples.find(
        (item) =>
          item.pedestrian?.blocking &&
          item.measured_linear_speed === 0 &&
          item.measured_angular_speed === 0,
      );
  if (!stop) return;
  const horizontal = crossing.center_x - stop.horizontal_position;
  const vertical = crossing.center_y - stop.vertical_position;
  const distance = stopping?.stop_distance ?? Math.hypot(horizontal, vertical);
  const length = distance * scale;
  if (!length) return;
  const angle = (Math.atan2(-vertical, horizontal) * 180) / Math.PI;
  // 치수선은 주행 궤적 바로 옆에 평행하게 그린다. 정지점과 횡단 지점의 중심은 그대로 둔다.
  const offset = scale * 0.47;
  const caption = `정지 시 간격 ${distance.toFixed(3)} m`;
  description.textContent = `정지한 로봇 중심에서 보행자 횡단 지점까지 ${distance.toFixed(3)} m`;
  guide.innerHTML = `<g transform="translate(${screenX(stop.horizontal_position)} ${screenY(stop.vertical_position)}) rotate(${angle})">
    <path d="M0 0V${-offset - 4}M${length} 0V${-offset - 4}" stroke="#6054a6" stroke-width="1.6"/>
    <path d="M0 ${-offset}H${length}" stroke="#6054a6" stroke-width="2.5"/>
    <circle r="5" fill="#6054a6" stroke="white" stroke-width="2"/>
    <circle cx="${length}" r="5" fill="#d14e35" stroke="white" stroke-width="2"/>
  </g>
  <g transform="translate(${originX - Math.max(140, (layout.width * scale) / 2)} ${(-layout.height * scale) / 2 + originY - 14})">
    <path d="M0 -4V4M0 0H17M17 -4V4" fill="none" stroke="#6054a6" stroke-width="2.2"/>
    <text x="24" y="5" fill="#51428d" font-size="15" font-weight="700">${caption}</text>
  </g>`;
}

export function drawTrajectory(samples, crossing, stopping) {
  const current = samples.at(-1);
  const person = current?.pedestrian;
  const marker = element("pedestrian");
  marker.setAttribute("visibility", person?.visible ? "visible" : "hidden");
  if (person?.visible)
    marker.setAttribute(
      "transform",
      `translate(${screenX(person.x)} ${screenY(person.y)}) scale(${scale / 52})`,
    );
  // 회차가 끝난 뒤에도 횡단한 지점을 확인할 수 있도록 이동 구간만 점선으로 남긴다.
  const trace = samples.filter((item) => item.pedestrian?.visible);
  element("crossing").innerHTML = "";
  if (crossing && trace.length) {
    const first = trace[0].pedestrian,
      last = trace.at(-1).pedestrian;
    element("crossing").innerHTML =
      `<path stroke="#c23d2b" stroke-width="2.5" stroke-dasharray="3 4" d="M${screenX(first.x)} ${screenY(first.y)}L${screenX(last.x)} ${screenY(last.y)}"/>`;
  }
  drawStopDistance(samples, crossing, stopping);
  const horizontal = current?.horizontal_position ?? 0;
  const vertical = current?.vertical_position ?? 0;
  const heading = current?.heading_degrees ?? 0;
  // 화살표와 속도 모두 Turtlesim의 /pose 수신값을 사용한다.
  element("trail").setAttribute(
    "d",
    samples
      .map(
        (point, number) =>
          (number ? "L" : "M") +
          screenX(point.horizontal_position) +
          " " +
          screenY(point.vertical_position),
      )
      .join(""),
  );
  // 원본 아이콘의 지름은 40이다. 화면에서는 테이블 한 변의 80%로 표시한다.
  // 측정과 충돌 검사는 제어 노드에서 받은 실제 중심 좌표를 그대로 사용한다.
  const robotScale = (scale * 0.8) / 40;
  element("robot").setAttribute("visibility", "visible");
  element("robot").setAttribute(
    "transform",
    `translate(${screenX(horizontal)} ${screenY(vertical)}) rotate(${-heading}) scale(${robotScale})`,
  );
  const metric = (name, value, unit, digits = 2) => {
    element(name).innerHTML =
      current && Number.isFinite(value)
        ? Number(value).toFixed(digits) + "<small> " + unit + "</small>"
        : "—";
  };
  metric("horizontal-position", horizontal, "m");
  metric("vertical-position", vertical, "m");
  metric("heading", heading, "°", 1);
  metric("forward-speed", current?.measured_linear_speed, "m/s");
  metric("turning-rate", (current?.measured_angular_speed * 180) / Math.PI, "°/s", 1);
  metric("stamp", current?.elapsed_seconds, "초");
}

export function verdict(report) {
  const outcomes = report.checkpoints.map((point) => point.verdict);
  if (report.safety?.verdict === "FAIL") return "FAIL";
  if (report.observation_gap) outcomes.push("INCOMPLETE");
  if (report.safety) outcomes.push(report.safety.verdict);
  if (report.stopping) outcomes.push(report.stopping.verdict);
  for (const speed of Object.values(report.speeds || {})) outcomes.push(speed.verdict);
  return outcomes.includes("FAIL") ? "FAIL" : outcomes.includes("INCOMPLETE") ? "INCOMPLETE" : "PASS";
}

function appendRow(body, values) {
  const row = body.insertRow();
  for (const value of values) row.insertCell().textContent = value;
  return row;
}

export function displayExpectations(parameters, stopping, crossing, plan) {
  // 실행 전에 주행 시간만 보여 준다. 회차별 횡단 지점이 정해지면 이후 검사 시점에 대기 시간을 더한다.
  const column = element("expected-time");
  column.textContent = parameters.obstacle && !crossing ? "주행 (초)" : "경과 (초)";
  column.title =
    parameters.obstacle && !crossing ? "실행 전 횡단 대기 시간 제외" : "출발 이후 경과 시간";
  // 신호를 기다리며 이동하는 시간은 주행에 이미 포함된다. 정지 대기 시간만 더한다.
  const signalDelay = (parameters.stop_signal_delay_milliseconds ?? 0) / 1000;
  const crossingSeconds = Math.max(0, (crossing?.duration_seconds ?? plan?.crossing_seconds ?? 0) - signalDelay);
  const targets = targetsFor(parameters, plan);
  element("criteria").textContent = parameters.obstacle
    ? `장애물 횡단 지점까지 ${stopping.stop_distance} m 이상 남기고 정지 · ${stopping.response_seconds * 1000} ms 이내`
    : "위치 오차 ≤ 0.15 m　방향 오차 ≤ 3°　표본 시간차 ≤ 80 ms";
  const body = element("expected-points");
  body.replaceChildren();
  for (const [name, horizontal, vertical, heading, seconds] of targets) {
    const elapsed =
      crossing?.entry_seconds != null && seconds > crossing.entry_seconds + signalDelay
        ? seconds + crossingSeconds
        : seconds;
    if (parameters.random_table && !plan?.path) {
      appendRow(body, ["서빙", "120 미만", "회차별 자동 선택", "테이블 방향"]);
      continue;
    }
    appendRow(body, [
      name,
      elapsed.toFixed(2),
      `(${readable(horizontal)}, ${readable(vertical)})`,
      readable(heading),
    ]);
  }
  const seconds = targets.at(-1)[4] + (parameters.obstacle ? crossingSeconds : 0);
  element("duration").textContent = `회당 ${seconds.toFixed(2)}초 × ${parameters.repetitions}회`;
  if (parameters.scenario === "delivery") {
    column.textContent = "제한 (초)";
    column.title = "서빙 제한 시간";
    body.rows[0].cells[1].textContent = "120 미만";
    element("duration").textContent =
      `${parameters.repetitions}회 · ${plan?.table_number ? plan.table_number + "번 테이블" : parameters.random_table ? "랜덤 주행" : "지정 위치"}`;
    if (!parameters.obstacle)
      element("criteria").textContent = "무충돌 · 위치 ≤ 0.15 m · 방향 ≤ 3° · 정차 ≥ 0.4초";
  }
  element("criteria").title = parameters.obstacle
    ? `정지 시 로봇 중심에서 횡단 지점까지 ${stopping.stop_distance} m 이상 · 정지 유지 ${stopping.hold_seconds}초 이상 · 무충돌 · 등속 주행 시 신호 지연 중 약 ${(parameters.linear_speed * signalDelay).toFixed(2)} m 이동`
    : "위치 오차 0.15 m 이하, 방향 오차 3° 이하, 표본 시간차 80 ms 이하";
}

function gapLabel(gap) {
  if (gap.cause === "stale_pose") return "자세 수신 지연";
  if (gap.cause === "sampling_delay") return "표본 수집 지연";
  return "수신·수집 지연";
}

// 완료된 회차의 요약만 사용한다. 충돌로 도달하지 못한 목표의 오차와
// 수집하지 못한 값은 0으로 표시하지 않는다.
function resultNote(report) {
  if (report.stopping?.collision) return "보행자 충돌";
  if (report.safety?.collision) return "구조물 충돌";
  if (report.safety?.guard) return report.safety.guard === "timeout" ? "시간 초과" : "보호 정지";
  const outcome = verdict(report);
  if (outcome === "PASS") return report.stopping ? "정지 후 재출발" : "정상";
  if (outcome === "INCOMPLETE" && report.observation_gap) return gapLabel(report.observation_gap);
  if (report.stopping?.verdict === outcome) return report.stopping.reason;
  if (report.safety?.verdict === outcome) return "관측 공백";
  if (report.speeds?.linear_speed?.verdict === outcome)
    return outcome === "FAIL" ? "선속도 이탈" : "선속도 보류";
  if (report.speeds?.angular_speed?.verdict === outcome)
    return outcome === "FAIL" ? "각속도 이탈" : "각속도 보류";
  return outcome === "FAIL" ? "목표 미충족" : "표본 부족";
}

export function appendIteration(report, number) {
  const stop = report.stopping;
  const lastPoint = report.checkpoints.at(-1);
  const format = (value, digits) => (value == null ? "—" : value.toFixed(digits));
  const row = appendRow(element("iteration-rows"), [
    "",
    report.table_number ? report.table_number + "번" : "",
    format(stop?.collision_seconds ?? lastPoint?.sample_seconds, 2),
    format(stop?.collision ? null : lastPoint?.position_error, 3),
    format(stop?.collision ? null : lastPoint?.heading_error_degrees, 2),
    format(stop?.stop_distance, 3),
    format(stop?.response_seconds == null ? null : stop.response_seconds * 1000, 1),
    format(report.speeds?.linear_speed?.measured_mean, 2),
    format(report.speeds?.angular_speed?.measured_mean, 2),
    resultNote(report),
  ]);
  // 전체 보기와 패널에서 같은 행을 사용한다. 열의 의미도 표 머리글과 일치시킨다.
  for (const heading of element("iteration-table").tHead.rows[0].cells)
    if (heading.className) row.cells[heading.cellIndex].className = heading.className;
  const outcome = verdict(report);
  const badge = document.createElement("span");
  badge.className = "badge " + outcome;
  badge.textContent = outcome === "INCOMPLETE" ? "보류" : outcome;
  row.insertCell().append(badge);
  const button = document.createElement("button");
  button.type = "button";
  button.disabled = true;
  button.textContent = number + "회";
  button.setAttribute("aria-label", number + "회차 상세 결과");
  row.cells[0].append(button);
}

// 측정값은 최종 판정에 쓰인 표본에서 가져온다. 표본이 없을 때 0으로 표시하면 오차가 없는 것으로 오해할 수 있다.
export function displayActual(report, samples) {
  const body = element("points");
  body.replaceChildren();
  // 충돌로 중단된 경로는 아직 도달하지 못한 단계 대신 충돌 순간의 수신 좌표를 보여 준다.
  const collisionTime = report.stopping?.collision_seconds;
  const points =
    collisionTime == null
      ? report.checkpoints
      : [
          ...report.checkpoints.filter((point) => point.sample_seconds < collisionTime),
          { name: "충돌", sample_seconds: collisionTime, verdict: "FAIL" },
        ];
  for (const point of points) {
    const actual = samples.find((item) => item.elapsed_seconds === point.sample_seconds);
    const row = appendRow(body, [
      point.name,
      actual?.elapsed_seconds.toFixed(2) ?? "—",
      actual
        ? `(${actual.horizontal_position.toFixed(2)}, ${actual.vertical_position.toFixed(2)})`
        : "—",
      actual?.heading_degrees.toFixed(1) ?? "—",
      point.position_error?.toFixed(3) ?? "—",
      point.heading_error_degrees?.toFixed(2) ?? "—",
    ]);
    const badge = document.createElement("span");
    badge.className = "badge " + point.verdict;
    badge.textContent = point.verdict === "INCOMPLETE" ? "보류" : point.verdict;
    row.insertCell().append(badge);
  }
  // 표본 하나라도 허용 범위를 벗어나면 평균이 정상이어도 실패로 표시한다.
  const speeds = Object.entries(report.speeds || {});
  const details = element("speed-body");
  details.replaceChildren();
  const button = element("speed-metrics");
  button.hidden = !speeds.length;
  const speedLabels = [];
  const number = (value) => (value == null ? "—" : Number(value.toFixed(3)).toString());
  for (const [axis, speed] of speeds) {
    const label = axis === "linear_speed" ? "선속도" : "각속도";
    const outcome = speed.verdict === "INCOMPLETE" ? "보류" : speed.verdict;
    const row = appendRow(details, [
      label,
      number(speed.expected),
      number(speed.commanded_peak),
      number(speed.measured_mean),
      number(speed.measured_peak),
      number(speed.maximum_error),
      speed.stable_samples,
      outcome,
    ]);
    row.lastElementChild.dataset.result = speed.verdict;
    speedLabels.push(
      speed.measured_mean == null
        ? `${label} 최대 ${number(speed.measured_peak)} / ${number(speed.expected)} ${speed.unit}`
        : `${label} ${number(speed.expected)} → ${number(speed.measured_mean)} ${speed.unit}`,
    );
  }
  const speedResults = speeds.map(([, speed]) => speed.verdict);
  button.dataset.result = speedResults.includes("FAIL")
    ? "FAIL"
    : speedResults.includes("INCOMPLETE")
      ? "INCOMPLETE"
      : "PASS";
  button.textContent = `${speedLabels.join(" · ")}　${button.dataset.result === "INCOMPLETE" ? "보류" : button.dataset.result} ↗`;
  button.title = "설정 → 실측 평균 · 속도 검증 상세 보기";
  const metrics = element("stop-metrics");
  metrics.hidden = !report.stopping && !report.safety;
  const safety = report.safety;
  const safetyLabel = safety?.collision
    ? `충돌 ${safety.collision}`
    : safety?.guard
      ? `보호 정지 ${safety.guard}`
      : safety?.verdict === "INCOMPLETE"
        ? "관측 공백"
        : "충돌 없음";
  metrics.textContent = safety ? safetyLabel : "";
  metrics.dataset.result = report.stopping?.verdict ?? safety?.verdict ?? "";
  if (report.stopping) {
    const stop = report.stopping;
    const duration =
      stop.response_seconds == null ? "정지 미확인" : `${(stop.response_seconds * 1000).toFixed(1)} ms`;
    const gap = stop.stop_distance == null ? "" : `횡단 지점 ${stop.stop_distance.toFixed(3)} m 전`;
    const status = stop.verdict === "INCOMPLETE" ? "보류" : stop.verdict;
    metrics.textContent = stop.collision
      ? `보행자 충돌 · 중심 간 거리 ${stop.minimum_clearance.toFixed(3)} m · FAIL`
      : [safety?.verdict === "FAIL" ? safetyLabel : "", gap, duration, stop.reason, status]
          .filter(Boolean)
          .join(" · ");
  }
  // 정지 시험이 끝난 뒤 생긴 공백도 전체 주행에는 표시한다. 관측된 충돌이 우선이다.
  const gap = report.observation_gap;
  metrics.title = "";
  if (gap && verdict(report) === "INCOMPLETE") {
    const milliseconds = (seconds) => (seconds * 1000).toFixed(1);
    metrics.hidden = false;
    metrics.dataset.result = "INCOMPLETE";
    metrics.textContent = `${gap.elapsed_seconds.toFixed(2)}초 · ${gapLabel(gap)} · 보류`;
    metrics.title = `마지막 자세 수신 후 ${milliseconds(gap.pose_age_seconds)} ms · 표본 간격 ${milliseconds(gap.sample_interval_seconds)} ms · 한도 ${milliseconds(gap.limit_seconds)} ms`;
  }
  element("status").dataset.result = verdict(report);
  element("status").textContent =
    `${report.stopping?.collision ? "보행자 충돌" : "검증 완료"} · ${verdict(report) === "INCOMPLETE" ? "보류" : verdict(report)}`;
  element("empty").hidden = true;
  element("measurements").hidden = false;
}

export function displaySummary(summary) {
  const counts = summary.counts;
  element("totals").hidden = false;
  const rate =
    summary.pass_rate == null ? "통과율 —" : `통과율 ${(summary.pass_rate * 100).toFixed(1)}%`;
  element("summary").innerHTML =
    `<strong>${rate}</strong> 통과 ${counts.PASS}　실패 ${counts.FAIL}　보류 ${counts.INCOMPLETE}`;
  element("statistics").hidden = !summary.position_error;
  if (!summary.position_error) return;
  const body = element("statistics-body");
  body.replaceChildren();
  for (const [name, values] of [
    ["위치 (m)", summary.position_error],
    ["방향 (°)", summary.heading_error_degrees],
  ]) {
    const numbers = [values.mean, values.maximum, values.standard_deviation, values.percentile_95];
    appendRow(body, [name, ...numbers.map((value) => value.toFixed(3))]);
  }
}
