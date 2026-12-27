// 제어 노드가 보낸 회차별 원문은 그대로 두고 두 화면에서 같은 표시 설정을 사용한다.
const detail = document.getElementById("log-detail");
const expand = document.getElementById("expand-log");
const panel = document.getElementById("drive-log");
const fullLog = document.getElementById("full-log");
const switches = document.querySelectorAll(".format-log");
let original = "";
let formatted = false;

// 한 줄이 하나의 JSON 객체다. JSON이 아닌 진단 메시지도 버리지 않는다.
function formatLine(line) {
  if (!line.trim()) return line;
  try {
    JSON.parse(line);
  } catch {
    return line;
  }
  // 숫자와 따옴표 안의 문자열은 그대로 유지하고 구조 기호 주위 공백만 바꾼다.
  // 예를 들어 속도 0.0은 0으로 변환하지 않고, 문자열 안의 쉼표 뒤에는 줄을 바꾸지 않는다.
  let depth = 0;
  const newline = () => "\n" + "  ".repeat(depth);
  return line.replace(/"(?:\\.|[^"\\])*"|\{\s*\}|\[\s*\]|[{}\[\],:]|\s+/g, (token) => {
    switch (token) {
      case "{":
      case "[":
        depth++;
        return token + newline();
      case "}":
      case "]":
        depth--;
        return newline() + token;
      case ",":
        return "," + newline();
      case ":":
        return ": ";
      default:
        return token.trim();
    }
  });
}

// 필드 이름을 값과 구분한다. 로그 안에 태그가 있어도 HTML로 실행되지 않게 텍스트만 넣는다.
function formattedLog(output) {
  const text = output.split("\n").map(formatLine).join("\n");
  const fragment = document.createDocumentFragment();
  let start = 0;
  for (const match of text.matchAll(/^ *"(?:\\.|[^"\\])*"(?=: )/gm)) {
    const field = document.createElement("span");
    field.className = "log-field";
    field.textContent = match[0];
    fragment.append(text.slice(start, match.index), field);
    start = match.index + match[0].length;
  }
  fragment.append(text.slice(start));
  return fragment;
}

function renderLog(appendFrom = 0) {
  const output = original.slice(appendFrom);
  const content = formatted ? formattedLog(output) : document.createTextNode(output);
  for (const view of [panel, fullLog]) {
    const scrollRange = view.scrollHeight - view.clientHeight;
    const atBottom = scrollRange - view.scrollTop < 6;
    const progress = scrollRange > 0 ? view.scrollTop / scrollRange : 0;
    const nodes = view === panel ? content.cloneNode(true) : content;
    if (appendFrom) view.append(nodes);
    else view.replaceChildren(nodes);
    // 실시간으로 새 줄이 들어와도 위로 스크롤해 살펴보던 구간을 유지한다.
    if (atBottom) view.scrollTop = view.scrollHeight;
    else if (!appendFrom) view.scrollTop = progress * (view.scrollHeight - view.clientHeight);
  }
}

for (const button of switches) {
  button.onclick = () => {
    formatted = !formatted;
    for (const control of switches) control.setAttribute("aria-checked", String(formatted));
    renderLog();
  };
}
expand.onclick = () => detail.showModal();

export function displayLog({ raw_log: rawLog = "", iteration } = {}) {
  if (original === rawLog) return;
  expand.hidden = !rawLog;
  if (!rawLog) detail.close();
  document.getElementById("log-run").textContent = iteration ? iteration + "회차" : "";
  document.getElementById("log-title").textContent = iteration
    ? iteration + "회차 주행 로그"
    : "주행 로그";
  // 같은 회차에서 완성된 줄 다음에 추가된 부분만 처리한다.
  const appendFrom = original.endsWith("\n") && rawLog.startsWith(original) ? original.length : 0;
  original = rawLog;
  renderLog(appendFrom);
}

// 넓은 화면에서는 지도와 로그 사이의 경계를, 좁은 화면에서는 로그 상단을 옮긴다.
function setupLogResize() {
  const handle = document.getElementById("resize-log");
  const log = document.getElementById("log-panel");
  const dashboard = document.querySelector("main");
  const plot = document.querySelector(".plot");
  const stacked = window.matchMedia("(max-width: 760px)");
  let drag = null;

  function bounds() {
    const mapBox = plot.getBoundingClientRect();
    const logBox = log.getBoundingClientRect();
    if (stacked.matches) {
      // 표의 행 수가 달라져도 지도에 필요한 높이는 남겨 둔다.
      const minimumMap = parseFloat(getComputedStyle(plot).minHeight);
      const minimum = parseFloat(getComputedStyle(log).getPropertyValue("--minimum-log-height"));
      const available =
        logBox.height + mapBox.height - Math.max(0, dashboard.scrollHeight - dashboard.clientHeight);
      return {
        size: logBox.height,
        minimum,
        maximum: Math.max(minimum, Math.floor(available - minimumMap)),
      };
    }
    const available = mapBox.width + logBox.width;
    const minimumMap = Math.min(400, available * 0.58);
    return {
      size: logBox.width,
      minimum: Math.min(190, Math.round(available * 0.26)),
      maximum: Math.floor(available - minimumMap),
    };
  }

  function resize(requested) {
    const property = stacked.matches ? "--log-height" : "--log-width";
    const { minimum, maximum } = bounds();

    if (requested === undefined) dashboard.style.removeProperty(property);
    else dashboard.style.setProperty(property, Math.max(minimum, Math.min(maximum, requested)) + "px");
  }

  // 패널 너비에 따라 줄바꿈이 달라진다. 스크롤 위치를 비율로 보존하고 끝에 있으면 새 로그를 따라간다.
  let readingPosition = 1;
  panel.addEventListener("scroll", () => {
    const range = panel.scrollHeight - panel.clientHeight;
    readingPosition = range - panel.scrollTop < 6 ? 1 : panel.scrollTop / range;
  });
  const observer = new ResizeObserver(() => {
    if (!log.clientWidth) return;
    const { size, minimum, maximum } = bounds();
    if (size > maximum + 1 || size < minimum - 1) {
      requestAnimationFrame(() => {
        if (log.clientWidth) resize(bounds().size);
      });
    }
    panel.scrollTop = readingPosition * (panel.scrollHeight - panel.clientHeight);
    handle.setAttribute("aria-orientation", stacked.matches ? "horizontal" : "vertical");
    handle.setAttribute("aria-valuemin", minimum);
    handle.setAttribute("aria-valuemax", maximum);
    handle.setAttribute("aria-valuenow", Math.round(size));
    handle.setAttribute(
      "aria-valuetext",
      (stacked.matches ? "높이 " : "너비 ") + Math.round(size) + " px",
    );
  });
  observer.observe(log);
  observer.observe(plot);

  const coordinate = (event) => (stacked.matches ? event.clientY : event.clientX);
  handle.onpointerdown = (event) => {
    if (event.button !== 0 || !event.isPrimary) return;
    handle.setPointerCapture(event.pointerId);
    drag = { pointer: event.pointerId, start: coordinate(event), size: bounds().size };
    handle.classList.add("dragging");
  };
  handle.onpointermove = (event) => {
    if (drag?.pointer === event.pointerId) resize(drag.size + drag.start - coordinate(event));
  };
  handle.onlostpointercapture = () => {
    drag = null;
    handle.classList.remove("dragging");
  };
  handle.ondblclick = () => resize();
  handle.onkeydown = (event) => {
    const { size, minimum, maximum } = bounds();
    const step = event.shiftKey ? 50 : 10;
    switch (event.key) {
      case "ArrowLeft":
      case "ArrowUp":
        resize(size + step);
        break;
      case "ArrowRight":
      case "ArrowDown":
        resize(size - step);
        break;
      case "Home":
        resize(minimum);
        break;
      case "End":
        resize(maximum);
        break;
      case "Enter":
        resize();
        break;
      default:
        return;
    }
    event.preventDefault();
    event.stopPropagation();
  };
}
setupLogResize();
