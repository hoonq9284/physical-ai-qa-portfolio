import { servicePoint, setupRestaurant } from "./restaurant.js";
import { displayLog } from "./drive-log.js";
import {
  drawPlan,
  mapPosition,
  showPointer,
  drawTrajectory,
  displayActual,
  appendIteration,
  displayExpectations,
  displaySummary,
  verdict,
} from "./trajectory.js";

const element = (name) => document.getElementById(name);
const statusNames = {
  manual: "준비 완료",
  automatic: "주행 중",
  waiting: "연결 대기",
  resetting: "초기화 중",
  completed: "검증 완료",
  stopped: "중단됨",
};
const request = async (path, options = {}) => {
  const response = await fetch(path, { ...options, signal: AbortSignal.timeout(5000) });
  if (!response.ok) {
    const error = await response.json().catch(() => ({}));
    throw new Error(error.error || "연결 상태를 확인하세요.");
  }
  return response.json();
};

export function startControls({
  fields,
  scenarios,
  stopping,
  speed_tolerance: speedTolerance,
  layout: defaultLayout,
}) {
  let layout = structuredClone(defaultLayout);
  // 매장 없이 실행한 주행을 볼 때는 빈 지도만 그린다. 편집하던 매장은 다음 설정에 재사용한다.
  const openFloor = { width: 10, height: 10, tables: [] };
  let showOpenFloor = false;
  const visibleLayout = () => (showOpenFloor ? openFloor : layout);

  function defaultDestination() {
    const point = layout.tables.length ? servicePoint(layout, layout.tables[0]) : { x: 1, y: 0 };
    return { target_x: point.x, target_y: point.y, table_number: point.tableNumber };
  }
  let previewNumber = 0,
    planReady = false;
  function showLayout(withoutLayout = false) {
    showOpenFloor = withoutLayout;
    if (showOpenFloor) {
      element("layout-label").textContent = "매장 미지정 · 테이블 없음";
      return;
    }
    element("layout-label").textContent =
      `${layout.width} × ${layout.height} m · ${layout.tables.length}개 테이블`;
  }
  let manualReady = false, resetNeeded = false, resetPending = false;
  function resetManual() {
    release();
    showLayout();
    drawPlan(null, layout);
    manualReady = false;
    resetNeeded = true;
    updateButtons();
    syncManualLayout();
  }

  function syncManualLayout() {
    // 첫 자세가 오기 전에는 요청을 보류한다. 접수만으로는 가드가 적용됐다고 볼 수 없다.
    if (!manual || !resetNeeded || !connected || busy || resetPending) return;
    resetNeeded = false;
    resetPending = true;
    send("reset", layout).then((accepted) => {
      resetPending = false;
      if (!accepted) resetNeeded = true;
    });
  }
  setupRestaurant(
    () => layout,
    (next) => {
      layout = next;
      showLayout();
      const values = parameters();
      // 배치를 바꾸면 테이블 번호와 좌표가 달라질 수 있으므로 첫 서빙 지점을 새로 제안한다.
      if (values.scenario === "delivery") {
        manualDestination = defaultDestination();
        Object.assign(values, manualDestination);
      }
      createFields(values);
      if (manual) resetManual();
      else edit();
    },
  );
  showLayout();
  const form = element("parameters"),
    scenario = element("scenario"),
    iteration = element("iteration");
  const iterationList = element("iteration-list");
  const iterationTable = element("iteration-table");
  const iterationRows = element("iteration-rows");
  const allResults = element("all-results");
  let selectionRequest = 0;
  let manual = false,
    connected = false,
    busy = false,
    submitted = false,
    dirty = false;
  let lastState, activeIdentifier, lastDisplay, archive;
  const message = (text) => (element("message").textContent = text);
  const obstacle = element("obstacle");
  const randomTable = element("random-table");
  const randomEnabled = () =>
    scenario.value === "delivery" && randomTable.getAttribute("aria-checked") === "true";
  const coordinateNames = ["target_x", "target_y"];
  // 자동 선택 시에는 직접 입력한 좌표를 요청에서 제외한다. 모드를 끄면 편집하던 값을 복원한다.
  // 같은 정차 좌표라도 선택한 테이블에 따라 마지막 회전 방향은 다르다.
  let manualDestination, selectedTableNumber;
  randomTable.onclick = () => {
    const values = parameters();
    if (randomEnabled()) {
      delete values.random_table;
      Object.assign(values, manualDestination);
    } else {
      manualDestination = {
        target_x: values.target_x,
        target_y: values.target_y,
        table_number: selectedTableNumber,
      };
      values.random_table = true;
    }
    createFields(values);
    randomTable.focus({ preventScroll: true });
    edit();
  };
  const signalDelay = element("stop-signal-delay");
  const delayRules = fields.stop_signal_delay_milliseconds;
  Object.assign(signalDelay, { min: delayRules.min, max: delayRules.max, value: delayRules.default });
  signalDelay.oninput = edit;
  element("speed-rule").textContent =
    `같은 속도 명령이 80 ms 이상 유지된 구간의 Turtlesim 수신값을 검사합니다. 표본별 허용 오차는 설정값의 ±${speedTolerance * 100}%입니다.`;
  function setObstacle(enabled) {
    element("delay-option").hidden = !enabled;
    signalDelay.required = enabled;
    if (!enabled && !signalDelay.checkValidity()) signalDelay.value = delayRules.default;
    obstacle.setAttribute("aria-checked", String(enabled));
    obstacle.querySelector("span").textContent = enabled ? "있음" : "없음";
  }
  obstacle.onclick = () => {
    setObstacle(obstacle.getAttribute("aria-checked") !== "true");
    edit();
  };
  const map = element("map");
  const help = element("map-help");
  const hints = {
    delivery: "테이블 또는 빈 바닥 선택",
    route: "지도 클릭 · X, Y 각 ±4 m",
    forward: "원점 오른쪽 선택 · +X축",
    backward: "원점 왼쪽 선택 · −X축",
    arc: "오른쪽 위·아래 클릭 · 곡선",
  };
  function canPick() {
    return !busy && !submitted && !manual && !randomEnabled() && Boolean(hints[scenario.value]);
  }
  function selection(event) {
    const { x, y } = mapPosition(event);
    const floor = visibleLayout();
    if (Math.abs(x) > floor.width / 2 || Math.abs(y) > floor.height / 2) return;
    if (scenario.value === "delivery") {
      const goal = servicePoint(layout, { x, y });
      return { ...goal, values: { target_x: goal.x, target_y: goal.y } };
    }
    if (Math.abs(x) > 4) return;
    if (scenario.value === "route" && Math.abs(y) <= 4 && Math.max(Math.abs(x), Math.abs(y)) >= 0.5)
      return { x, y, values: { distance: x, target_y: y } };
    if ((scenario.value === "forward" && x >= 0.5) || (scenario.value === "backward" && x <= -0.5))
      return { x, y: 0, values: { distance: Math.abs(x) } };
    if (scenario.value !== "arc" || x < 0 || !y || Math.abs(y) > 4) return;
    // +X 방향에서 출발해 선택한 점을 지나는 원호의 중심은 Y축 위에 있다.
    const radius = (x * x + y * y) / (2 * Math.abs(y));
    const sweep = 2 * Math.atan2(y, x);
    const speed = form.elements.linear_speed.valueAsNumber;
    const rate = ((speed / radius) * 180) / Math.PI;
    if (!Number.isFinite(rate) || rate > 120 || rate < 0.1 || radius * Math.abs(sweep) < 0.5) return;
    return {
      x,
      y,
      values: {
        arc_angle: Number(((sweep * 180) / Math.PI).toFixed(9)),
        angular_speed: Number(rate.toFixed(9)),
      },
    };
  }
  function showHint() {
    showPointer(null);
    help.textContent = canPick() ? hints[scenario.value] : "1칸 = 1 m";
  }
  map.onpointermove = (event) => {
    if (!canPick()) return;
    const selected = selection(event);
    showPointer(selected);
    help.textContent = selected ? `목표 (${selected.x}, ${selected.y}) m` : hints[scenario.value];
  };
  map.onpointerleave = showHint;
  map.onclick = (event) => {
    if (!canPick()) return;
    const selected = selection(event);
    if (!selected) {
      element("description-plan").textContent =
        scenario.value === "delivery"
          ? "매장 안의 테이블이나 빈 바닥을 선택하세요."
          : scenario.value === "arc"
            ? "X ≥ 0, Y ≠ 0, 반경과 속도 범위를 확인하세요."
            : hints[scenario.value] + " · 최소 0.5 m";
      return;
    }
    selectedTableNumber = selected.tableNumber;
    for (const [name, value] of Object.entries(selected.values)) form.elements[name].value = value;
    edit();
  };
  function parameters() {
    const values = { scenario: scenario.value };
    if (!showOpenFloor) values.layout = layout;
    for (const input of form.querySelectorAll("input[name]")) {
      if (input.readOnly) continue;
      if (input === signalDelay && element("delay-option").hidden) continue;
      values[input.name] = input.valueAsNumber;
    }
    if (randomEnabled()) values.random_table = true;
    else if (scenario.value === "delivery" && selectedTableNumber) values.table_number = selectedTableNumber;
    if (!obstacle.hidden) values.obstacle = obstacle.getAttribute("aria-checked") === "true";
    return values;
  }
  for (const [value, definition] of Object.entries(scenarios))
    scenario.add(new Option(definition.name, value));

  // 각 시나리오에 쓰는 조건만 노출한다. 범위와 초기값은 서버와 같은 파일에서 읽는다.
  function createFields(values = {}) {
    scenario.value = values.scenario || scenario.value;
    if (values.layout) layout = values.layout;
    selectedTableNumber = values.table_number;
    const container = element("fields");
    container.replaceChildren(scenario.parentElement);
    randomTable.hidden = scenario.value !== "delivery";
    randomTable.setAttribute("aria-checked", String(Boolean(values.random_table)));
    randomTable.querySelector("span").textContent = randomEnabled() ? "켜짐" : "꺼짐";
    obstacle.hidden = !scenarios[scenario.value].supports_obstacle;
    signalDelay.value = values.stop_signal_delay_milliseconds ?? delayRules.default;
    setObstacle(values.obstacle ?? false);
    for (const name of ["repetitions", ...scenarios[scenario.value].fields]) {
      const rules = { ...fields[name], ...scenarios[scenario.value].limits?.[name] };
      if (scenario.value === "delivery" && ["target_x", "target_y"].includes(name)) {
        const extent = name === "target_x" ? layout.width : layout.height;
        rules.max = Number((extent / 2 - 0.32).toFixed(2));
        rules.min = -rules.max;
      }
      const label = document.createElement("label");
      label.textContent = scenario.value === "route" && name === "distance" ? "목표 X" : rules.name;
      const range = document.createElement("small");
      range.textContent = rules.min < 0 ? `${rules.min} ~ ${rules.max}` : rules.min + "–" + rules.max;
      label.append(range);
      const field = document.createElement("div");
      field.className = "field";
      const input = document.createElement("input");
      Object.assign(input, {
        type: "number",
        name,
        min: rules.min,
        max: rules.max,
        required: true,
        step: name === "repetitions" ? 1 : "any",
        value: values[name] ?? rules.default,
      });
      if (randomEnabled() && coordinateNames.includes(name)) {
        range.textContent = "";
        input.readOnly = true;
        input.required = false;
        input.placeholder = "자동";
        input.value = "";
      }
      input.title = rules.min + " ~ " + rules.max + rules.unit;
      const unit = document.createElement("span");
      unit.textContent = rules.unit;
      field.append(input, unit);
      label.append(field);
      container.append(label);
      // 시나리오와 반복 횟수 다음에 목적지 선택 방식, 그 아래에 목표 좌표를 배치한다.
      if (name === "repetitions") container.append(randomTable);
    }
  }

  // 이전 회차의 표본이나 통계를 새 조건의 결과로 읽지 않도록 한꺼번에 비운다.
  function clearResults() {
    selectionRequest++;
    allResults.close();
    iterationList.append(iterationTable);
    iterationRows.replaceChildren();
    iterationList.hidden = element("show-list").hidden = element("expand-results").hidden = true;
    iteration.hidden =
      element("download").hidden =
      element("measurements").hidden =
      element("totals").hidden =
        true;
    displayLog();
    delete element("status").dataset.result;
    element("speed-metrics").hidden = true;
    element("speed-detail").close();
    element("stop-metrics").hidden = true;
    element("stop-metrics").replaceChildren();
    element("empty").textContent = "주행이 끝난 회차부터 결과가 표시됩니다.";
    element("empty").hidden = false;
    element("distribution").close();
    for (const name of ["points", "iteration", "summary", "statistics-body", "counter"]) {
      element(name).replaceChildren();
    }
    archive = null;
  }
  element("speed-metrics").onclick = () => element("speed-detail").showModal();
  element("statistics").onclick = () => element("distribution").showModal();

  function displayDestination(plan) {
    const description = element("description-plan");
    if (randomEnabled()) {
      const destination = plan.path?.at(-1);
      coordinateNames.forEach((name, index) => {
        form.elements[name].value = destination ? Number(destination[index].toFixed(3)) : "";
      });
      if (!destination) {
        description.textContent = `테이블 ${plan.eligible_count}개 중 회차마다 자동 선택`;
        return;
      }
    }
    const destination = plan.table_number ? plan.table_number + "번 테이블" : "지정 위치";
    const route = plan.path.length > 2 ? (plan.path.length - 2) + "개 경유점" : "직접 이동";
    description.textContent = `${destination} · ${plan.length.toFixed(2)} m · ${route}`;
  }

  // 반복 실행 중에는 결과 목록을 유지하면서 해당 회차의 목적지와 지도만 바꾼다.
  function displayRandomPlan(record) {
    if (!record.parameters.random_table || !record.plan?.path) return;
    displayDestination(record.plan);
    drawPlan(record.parameters, layout, record.plan);
    displayExpectations(record.parameters, stopping, record.crossing, record.plan);
  }

  async function preview(currentPlan = null) {
    const number = ++previewNumber;
    planReady = false;
    clearResults();
    const plan = element("description-plan");
    element("status").classList.remove("busy");
    updateButtons();
    if (!form.checkValidity() || !validGeometry()) {
      element("start").disabled = true;
      element("expected-points").replaceChildren();
      element("duration").textContent = "";
      element("criteria").textContent = "";
      element("status").textContent = "조건 확인";
      plan.textContent = !form.checkValidity()
        ? "각 항목을 허용 범위 안에서 입력하세요."
        : scenario.value === "arc"
          ? "곡선 길이 0.5 m 이상, 가로·세로 각각 4 m 이하로 설정하세요."
          : "X, Y 중 하나는 원점에서 0.5 m 이상 떨어져야 합니다.";
      element("criteria").textContent = plan.textContent;
      drawPlan(null, visibleLayout());
      return;
    }
    const values = parameters();
    if (values.random_table && !currentPlan) {
      for (const name of coordinateNames) form.elements[name].value = "";
    }
    // 실행 시와 같은 서버 경로 계산을 사용한다. 늦게 도착한 이전 편집 응답은 폐기한다.
    drawPlan(values, visibleLayout(), currentPlan);
    let path = currentPlan;
    if (!path) {
      element("expected-points").replaceChildren();
      element("duration").textContent = "";
      element("criteria").textContent = "";
      plan.textContent = "경로 확인 중";
      try {
        path = await request("plan", {
          method: "POST",
          headers: { "X-Lab": "motion", "Content-Type": "application/json" },
          body: JSON.stringify(values),
        });
      } catch (error) {
        if (number !== previewNumber || manual) return;
        plan.textContent = error.message;
        element("criteria").textContent = error.message;
        element("status").textContent = "조건 확인";
        element("status").title = error.message;
        return;
      }
      if (number !== previewNumber || manual) return;
    }
    element("status").title = "";
    planReady = true;
    updateButtons();
    if (values.scenario === "delivery") {
      displayDestination(path);
    } else if (values.scenario === "route") {
      const legs = [];
      if (values.distance)
        legs.push(`${Math.abs(values.distance)} m ${values.distance > 0 ? "전진" : "후진"}`);
      if (values.target_y)
        legs.push(
          values.target_y > 0 ? "90° 좌회전" : "90° 우회전",
          `${Math.abs(values.target_y)} m 전진`,
        );
      plan.textContent = legs.join(" → ");
    } else if (values.scenario === "arc") {
      const radius = values.linear_speed / ((values.angular_speed * Math.PI) / 180);
      plan.textContent = `전진 + ${values.arc_angle > 0 ? "좌회전" : "우회전"} · 반지름 ${radius.toFixed(2)} m`;
    } else if (values.scenario === "stop") {
      plan.textContent = "1초간 정지 상태를 유지하며 최대 오차를 측정합니다.";
    } else {
      const amount = values.angle ? `${values.angle}°` : `${values.distance} m`;
      plan.textContent = `${amount} ${scenarios[values.scenario].name} → 0.5초 정지`;
    }
    drawPlan(values, visibleLayout(), path);
    displayExpectations(values, stopping, null, path);
    element("status").textContent = values.random_table ? "자동 선택 대기" : "목표 미리보기";
  }
  function edit() {
    showLayout();
    dirty = true;
    lastDisplay = null;
    message("");
    preview();
  }
  scenario.onchange = () => {
    createFields(scenario.value === "delivery" ? defaultDestination() : {});
    edit();
  };
  element("fields").oninput = (event) => {
    // 사용자가 좌표를 다시 입력하면 이전 클릭으로 선택한 테이블과의 연결을 해제한다.
    if (coordinateNames.includes(event.target.name)) selectedTableNumber = undefined;
    if (event.target !== scenario) edit();
  };
  element("defaults").onclick = () => {
    createFields({ scenario: "delivery", layout: structuredClone(defaultLayout) });
    edit();
  };
  createFields();

  // POST는 명령 접수, GET /state는 실제 자세 수신 결과다. 순서가 바뀌지 않도록 요청을 직렬화한다.
  let pending = Promise.resolve(),
    heldCommand,
    repeatTimer;
  function send(command, values) {
    const movement = ["forward", "backward", "turn-left", "turn-right"].includes(command);
    pending = pending
      .then(async () => {
        if (movement && (command !== heldCommand || !manualReady)) return;
        if (movement) values = layout;
        await request("commands/" + command, {
          method: "POST",
          headers: { "X-Lab": "motion", "Content-Type": "application/json" },
          body: values ? JSON.stringify(values) : undefined,
        });
        message("");
        return true;
      })
      .catch((error) => {
        message(error.message);
        if (command === "run") {
          submitted = false;
          element("status").textContent = "실행 실패";
          updateButtons();
        }
      });
    return pending;
  }
  function validGeometry() {
    const values = parameters();
    if (values.scenario === "route")
      return Math.max(Math.abs(values.distance), Math.abs(values.target_y)) >= 0.5;
    if (values.scenario !== "arc") return true;
    const angle = (Math.abs(values.arc_angle) * Math.PI) / 180;
    const radius = values.linear_speed / ((values.angular_speed * Math.PI) / 180);
    return (
      radius * angle >= 0.5 - 1e-9 &&
      radius * Math.max(Math.sin(Math.min(angle, Math.PI / 2)), 1 - Math.cos(angle)) <= 4 + 1e-9
    );
  }
  function updateButtons() {
    for (const input of form.querySelectorAll("[name]"))
      input.disabled = busy || submitted || (input === signalDelay && element("delay-option").hidden);
    map.classList.toggle("editable", canPick());
    showHint();
    element("start").disabled =
      busy || !connected || submitted || !planReady || !form.checkValidity() || !validGeometry();
    element("stop").disabled = !connected || (!busy && !submitted);
    obstacle.disabled = busy || submitted;
    randomTable.disabled = busy || submitted;
    element("edit-layout").disabled = busy || submitted;
    element("defaults").disabled = busy || submitted;
    element("manual-tab").disabled = busy || submitted;
    for (const button of element("manual").querySelectorAll("button"))
      button.disabled =
        busy || !connected || (!manualReady && button.dataset.command && button.dataset.command !== "stop");
  }
  form.onsubmit = (event) => {
    event.preventDefault();
    if (!connected || busy || submitted || !planReady || !validGeometry()) return;
    const values = parameters();
    submitted = true;
    clearResults();
    updateButtons();
    element("status").textContent = "실행 요청 중";
    send("run", values);
  };
  element("stop").onclick = () => send("stop");
  element("reset").onclick = resetManual;

  // 수동 모드에서만 방향키를 해석한다. 숫자 입력 중 화살표 키가 로봇을 움직이지 않는다.
  function release() {
    if (!heldCommand) return;
    heldCommand = null;
    clearInterval(repeatTimer);
    document.querySelector(".pad .active")?.classList.remove("active");
    send("stop");
  }
  function press(command) {
    if (!manual || !connected || busy || heldCommand === command) return;
    if (command !== "stop" && !manualReady) return;
    if (heldCommand) release();
    if (command === "stop") {
      send("stop");
      return;
    }
    heldCommand = command;
    document.querySelector(`[data-command="${command}"]`).classList.add("active");
    send(command);
    repeatTimer = setInterval(() => send(command), 110);
  }
  const keys = {
    ArrowUp: "forward",
    ArrowDown: "backward",
    ArrowLeft: "turn-left",
    ArrowRight: "turn-right",
  };
  window.onkeydown = (event) => {
    if (document.querySelector("dialog[open]") || event.target.matches(".format-log, #expand-log"))
      return;
    if (event.target.matches("input,select,button") && !manual && !busy) return;
    if (event.key === " " && (busy || manual)) {
      event.preventDefault();
      if (!event.repeat) {
        if (heldCommand) release();
        else send("stop");
      }
    } else if (manual && keys[event.key]) {
      event.preventDefault();
      if (!event.repeat) press(keys[event.key]);
    }
  };
  window.onkeyup = (event) => {
    if (keys[event.key] === heldCommand) release();
  };
  window.onblur = release;
  for (const button of document.querySelectorAll("[data-command]")) {
    button.onpointerdown = (event) => {
      button.setPointerCapture(event.pointerId);
      press(button.dataset.command);
    };
    button.onlostpointercapture = () => {
      if (heldCommand === button.dataset.command) release();
    };
    button.oncontextmenu = (event) => event.preventDefault();
  }
  function switchMode(toManual) {
    release();
    manual = toManual;
    element("lab").classList.toggle("current", !manual);
    element("manual-tab").classList.toggle("current", manual);
    element("manual").hidden = !manual;
    element("setup").hidden = element("report").hidden = manual;
    document.body.classList.toggle("manual-mode", manual);
    lastDisplay = null;
    if (manual) {
      ++previewNumber;
      resetManual();
      clearResults();
    } else {
      delete form.dataset.experiment;
      preview();
    }
  }
  element("manual-tab").onclick = () => switchMode(true);
  element("lab").onclick = (event) => {
    event.preventDefault();
    if (manual) switchMode(false);
  };
  switchMode(false);

  // 전체 기록은 회차를 골라 보거나 저장할 때만 내려받는다.
  async function readArchive() {
    const identity = lastState.experiment_id;
    if (!archive || archive.runs[0]?.experiment_id !== identity) {
      const recordings = await request("runs");
      if (recordings.runs[0]?.experiment_id !== identity) throw new Error("실험이 변경되었습니다.");
      archive = recordings;
    }
    return archive;
  }
  // 회차별 표가 기본 화면이다. 클릭한 회차의 경로, 원문 로그, 상세 수치를 함께 교체한다.
  function showIterationList() {
    iterationList.hidden = false;
    element("expand-results").hidden = false;
    iteration.hidden =
      element("show-list").hidden =
      element("measurements").hidden =
      element("speed-metrics").hidden =
      element("stop-metrics").hidden =
      element("empty").hidden =
        true;
  }
  function revealSelection() {
    const selected = iterationRows.rows[iteration.selectedIndex];
    selected?.scrollIntoView({ block: "nearest" });
  }
  element("show-list").onclick = () => {
    showIterationList();
    revealSelection();
    iterationRows.rows[iteration.selectedIndex]?.querySelector("button").focus({ preventScroll: true });
  };
  element("expand-results").onclick = () => {
    // 100회까지 쌓이는 표를 복제하지 않고 전체 보기로 옮긴다.
    element("expanded-list").append(iterationTable);
    allResults.showModal();
    element("expanded-list").scrollTop = 0;
  };
  allResults.onclose = () => {
    iterationList.append(iterationTable);
    if (!iterationList.hidden) revealSelection();
  };

  async function selectIteration(index) {
    const requestNumber = ++selectionRequest;
    try {
      const record = (await readArchive()).runs[index];
      if (
        requestNumber !== selectionRequest ||
        dirty ||
        busy ||
        submitted ||
        manual ||
        record?.experiment_id !== activeIdentifier
      )
        return;
      allResults.close();
      iteration.value = String(index);
      for (const row of iterationRows.rows)
        row.classList.toggle("selected", row.sectionRowIndex === index);
      iterationList.hidden = element("expand-results").hidden = true;
      iteration.hidden = element("show-list").hidden = false;
      displayRandomPlan(record);
      drawTrajectory(record.samples, record.crossing, record.report.stopping);
      displayExpectations(record.parameters, stopping, record.crossing, record.plan);
      displayLog(record);
      displayActual(record.report, record.samples);
      element("status").textContent =
        iteration.selectedOptions[0].textContent + (lastState.status === "stopped" ? " · 중단" : "");
    } catch (error) {
      if (requestNumber === selectionRequest) message(error.message);
    }
  }
  iteration.onchange = () => selectIteration(Number(iteration.value));
  iterationRows.onclick = (event) => {
    const row = event.target.closest("tr");
    if (row && !row.querySelector("button").disabled) selectIteration(row.sectionRowIndex);
  };

  function updateIterations(state) {
    const count = state.results.length;
    const canInspect = state.status === "completed" || state.status === "stopped";
    // 제어 노드가 보내는 results에는 종료된 회차만 있다. 자세를 수신할 때마다
    // 표 전체를 다시 만들면 스크롤 위치가 바뀌므로 새로 끝난 행만 추가한다.
    if (iterationRows.rows.length === count && iterationTable.dataset.ready === String(canInspect))
      return;
    showIterationList();
    iterationTable.dataset.ready = String(canInspect);
    iterationTable.classList.toggle("with-destination", Boolean(state.parameters.random_table));
    iterationTable.classList.toggle("with-obstacle", state.parameters.obstacle === true);
    const scrollArea = allResults.open ? element("expanded-list") : iterationList;
    const followLast = scrollArea.scrollHeight - scrollArea.clientHeight - scrollArea.scrollTop < 5;
    for (let index = iterationRows.rows.length; index < count; index++) {
      const report = state.results[index];
      appendIteration(report, index + 1);
      const result = verdict(report);
      iteration.add(new Option(`${index + 1}회 · ${result === "INCOMPLETE" ? "보류" : result}`, index));
    }
    displaySummary(state.summary);
    element("all-results-title").textContent =
      `회차별 주행 결과 · ${count} / ${state.parameters.repetitions}회${state.status === "stopped" ? " (중단)" : ""}`;
    element("expanded-summary").textContent = element("summary").textContent;
    element("results-note").textContent =
      (canInspect
        ? "회차를 선택하면 경로, 상세 결과와 주행 로그가 열립니다."
        : "실험 종료 후 회차별 상세 결과를 열 수 있습니다.") +
      " 오차는 마지막 검사 지점 기준이며 속도는 정속 구간 평균입니다.";
    if (canInspect) {
      for (const row of iterationRows.rows) row.querySelector("button").disabled = false;
      // 중단된 회차는 화면에서 살펴볼 수 있지만 전체 실험 기록으로 내보내지는 않는다.
      element("download").hidden = state.status !== "completed";
      if (state.status === "completed") {
        iteration.selectedIndex = count - 1;
        iterationRows.rows[count - 1].classList.add("selected");
        element("status").dataset.result = verdict(state.report);
        element("status").textContent = iteration.selectedOptions[0].textContent;
      }
    }
    if (followLast) scrollArea.scrollTop = scrollArea.scrollHeight;
  }
  element("download").onclick = async () => {
    try {
      const contents = await readArchive();
      const link = document.createElement("a");
      link.href = URL.createObjectURL(
        new Blob([JSON.stringify(contents)], { type: "application/json" }),
      );
      link.download = "turtlesim-" + contents.runs[0].experiment_id.slice(0, 8) + ".json";
      link.click();
      setTimeout(() => URL.revokeObjectURL(link.href), 1000);
    } catch (error) {
      message(error.message);
    }
  };

  function render(state) {
    const currentBusy = ["resetting", "automatic"].includes(state.status);
    // 새 탭이나 새로고침에서는 끝난 실험의 결과를 복원하지 않는다.
    // 지금 실행 중인 실험에는 합류해 완료되는 회차를 계속 표시한다.
    if (!lastState && !currentBusy && state.experiment_id) {
      activeIdentifier = state.experiment_id;
      dirty = true;
    }
    const newExperiment = state.experiment_id && state.experiment_id !== activeIdentifier;
    // 명령 접수 직후 잠깐 남아 있는 이전 상태 때문에 실행 버튼이 다시 켜지지 않게 한다.
    if (newExperiment || currentBusy || state.status === "waiting" || state.error) submitted = false;
    if (newExperiment || currentBusy) {
      if (manual && state.experiment_id && currentBusy) switchMode(false);
      if (newExperiment) {
        activeIdentifier = state.experiment_id;
        archive = null;
        lastDisplay = null;
      }
      dirty = false;
    }
    busy = currentBusy;
    connected = state.status !== "waiting" && state.pose_available !== false;
    if (manual) {
      // 제어기가 재시작되면 수동 모드여도 배치가 비어 있다. 단순 자세 수신 지연은
      // 원점을 바꾸지 않도록, 이미 적용된 매장이 일치하면 다시 초기화하지 않는다.
      if (state.status === "manual" && !state.manual_layout && !resetPending) resetNeeded = true;
      syncManualLayout();
      manualReady = connected && !resetNeeded && !resetPending && state.status === "manual" &&
        JSON.stringify(state.manual_layout) === JSON.stringify(layout);
      if (!manualReady) release();
    }
    element("connection").textContent = connected ? "ROS 2 연결됨" : "자세 수신 대기";
    element("connection").classList.toggle("ready", connected);
    const key = [
      manual,
      manualReady,
      connected,
      state.experiment_id,
      state.status,
      state.results?.length ?? 0,
      state.guard,
      state.raw_log?.length,
      state.started_at,
      state.samples?.at(-1)?.elapsed_seconds,
    ].join("|");
    if (lastDisplay === key) return;
    // 다른 탭에서 실행한 실험도 전송된 조건대로 표시한다. 설정을 편집 중이라면
    // 이전 실험의 판정을 새 목표 옆에 덮어쓰지 않는다.
    lastDisplay = key;
    if (state.error) message(state.error);
    if (
      !manual &&
      state.parameters &&
      !dirty &&
      (newExperiment || form.dataset.experiment !== state.experiment_id)
    ) {
      createFields(state.parameters);
      showLayout(!state.parameters.layout);
      if (state.parameters.random_table && !manualDestination) manualDestination = defaultDestination();
      preview(state.plan || {});
      form.dataset.experiment = state.experiment_id;
    }
    updateButtons();
    if (!manual && (dirty || !state.parameters)) {
      element("status").classList.remove("busy");
      if (!connected) {
        clearResults();
        element("status").textContent = "연결 대기";
      } else if (!dirty && !planReady) preview();
      return;
    }
    element("status").classList.toggle("busy", busy);
    element("status").textContent =
      manual && state.status === "completed" ? "수동 대기" : statusNames[state.status];
    if (!manual && state.iteration !== lastState?.iteration) displayRandomPlan(state);
    drawTrajectory(state.samples || [], state.crossing, state.report?.stopping);
    if (manual) {
      if (!manualReady && state.status === "manual")
        element("status").textContent = resetPending || resetNeeded ? "매장 적용 중" : "위치 초기화 필요";
      else if (state.guard)
        element("status").textContent = state.guard === "wall" ? "벽 앞 정지" : "테이블 앞 정지";
      else if (state.samples?.at(-1)?.commanded_forward_speed) element("status").textContent = "주행 중";
      return;
    }
    if (
      state.parameters.obstacle &&
      (state.crossing?.entry_seconds !== lastState?.crossing?.entry_seconds ||
        state.status === "completed")
    )
      displayExpectations(state.parameters, stopping, state.crossing, state.plan);
    const count = state.results.length;
    displayLog(state);
    if (state.status === "automatic" && state.samples?.at(-1)?.pedestrian?.blocking)
      element("status").textContent = "보행자 횡단 중";
    element("counter").textContent = `${count} / ${state.parameters.repetitions}회 완료`;
    if (state.parameters.repetitions > 1) {
      if (count) updateIterations(state);
      else if (state.status === "stopped") element("empty").textContent = "완료된 회차가 없습니다.";
      return;
    }
    if (state.status !== "completed" || !count) return;
    displaySummary(state.summary);
    displayActual(state.report, state.samples);
    element("download").hidden = false;
  }

  // 조회가 느려져도 요청이 겹치지 않게 응답이 끝난 후 다음 조회를 예약한다.
  async function poll() {
    try {
      const state = await request("state");
      render(state);
      lastState = state;
    } catch (error) {
      connected = false;
      manualReady = false;
      submitted = false;
      clearResults();
      lastDisplay = null;
      release();
      updateButtons();
      element("connection").textContent = "연결 확인 중";
      element("connection").classList.remove("ready");
      element("status").textContent = "연결 끊김";
    }
    setTimeout(poll, !connected ? 1000 : busy || submitted || manual ? 100 : 450);
  }
  poll();
}
