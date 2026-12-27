// 매장 중심은 출발대다. 편집 지도와 주행 지도 모두 같은 미터 단위로 그린다.
const element = (name) => document.getElementById(name);
const snap = (value) => Math.round(value * 10) / 10;
export function floorDrawing(layout, scale, selected = -1) {
  const width = layout.width * scale,
    height = layout.height * scale;
  // 외벽은 매장 경계 바깥으로 그린다. 안쪽 격자의 한 변과 테이블 한 변은 같은 1 m다.
  const left = -width / 2,
    top = -height / 2;
  let floor = `<rect x="${left - 3}" y="${top - 3}" width="${width + 6}" height="${height + 6}" rx="5" fill="#526f80"/>
    <rect x="${left}" y="${top}" width="${width}" height="${height}" rx="2" fill="#fffefa"/>`;
  // 눈금자의 양 끝 사이가 정확히 한 칸이다. 가운데 눈금은 50 cm를 뜻한다.
  const rulerWidth = scale;
  floor += `<g transform="translate(${Math.max(140, width / 2) - rulerWidth} ${top - 14})" fill="#34536a">
    <path d="M0 -5V4M0 0H${rulerWidth}M${rulerWidth / 2} 0V-4M${rulerWidth} -5V4" fill="none" stroke="#34536a" stroke-width="2"/>
    <text text-anchor="end" x="-7" y="4" class="ruler-label" font-size="14" font-weight="650">1 m</text>
  </g>`;
  for (const direction of [1, -1]) {
    const horizontal = direction === 1;
    const limit = horizontal ? layout.width : layout.height;
    for (let index = Math.ceil(-limit / 2); index < limit / 2; index++) {
      if (Math.abs(index) === limit / 2) continue;
      const position = direction * scale * index;
      const line = horizontal
        ? `M${position} ${-height / 2}v${height}`
        : `M${-width / 2} ${position}h${width}`;
      const label = horizontal
        ? `x="${position}" y="${height / 2 + 17}"`
        : `x="${-width / 2 - 16}" y="${position + 4}"`;
      floor += `<path d="${line}" stroke="${index ? "#dfe6e8" : "#91aebd"}" ${index ? "" : 'stroke-dasharray="5 3"'}/><text ${label} fill="#547388" text-anchor="middle" font-size="12">${index}</text>`;
    }
  }
  floor += `<circle r="${scale * 0.34}" fill="#dbf6ef" stroke="#108875" stroke-dasharray="3 2"/>`;
  const tables = layout.tables
    .map(({ x, y }, index) => {
      // 좌석을 포함한 전체 그림을 1 × 1 m 안에 둬서 클릭 영역과 장애물 경계가 맞도록 한다.
      const active = index === selected;
      const edge = active ? "#bb5b0d" : "#92734f";
      const seat = active ? "#df8427" : "#839eac";
      return `<g data-table="${index}" transform="translate(${x * scale} ${-y * scale}) scale(${scale / 40})">
        <title>${index + 1}번 테이블 (${x}, ${y}) m · 1 × 1 m</title>
        <rect x="-20" y="-20" width="40" height="40" rx="5" fill="${active ? "#ffebca" : "#edf0ee"}"/>
        <path d="M-7 -18H7M-7 18H7M-18 -7V7M18 -7V7" stroke="${seat}" stroke-width="4" stroke-linecap="round"/>
        <rect x="-14" y="-14" width="28" height="28" rx="5" fill="${active ? "#ffd597" : "#f7e5c8"}" stroke="${edge}" stroke-width="1.4"/>
        <text y="5.5" text-anchor="middle" fill="#443727" font-size="16" font-weight="700">${index + 1}</text>
      </g>`;
    })
    .join("");
  return { floor, tables };
}

// 선택한 면의 0.4 m 바깥쪽에 정차한다. 중앙을 누르면 출발대 쪽을 기본으로 한다.
export function servicePoint(layout, position) {
  const table = layout.tables.find(
    (item) => Math.abs(item.x - position.x) <= 0.5 && Math.abs(item.y - position.y) <= 0.5,
  );
  if (!table) return position;
  let horizontal = position.x - table.x,
    vertical = position.y - table.y;
  if (Math.max(Math.abs(horizontal), Math.abs(vertical)) <= 0.2) {
    horizontal = -table.x;
    vertical = -table.y;
  }
  const tableNumber = layout.tables.indexOf(table) + 1;
  return Math.abs(horizontal) >= Math.abs(vertical)
    ? { x: snap(table.x + Math.sign(horizontal) * 0.9), y: table.y, tableNumber }
    : { x: table.x, y: snap(table.y + Math.sign(vertical) * 0.9), tableNumber };
}

function layoutProblem({ width, height, tables }) {
  for (const [index, { x, y }] of tables.entries()) {
    if (Math.min(width / 2 - Math.abs(x), height / 2 - Math.abs(y)) < 1.3 - 1e-9)
      return `${index + 1}번 테이블을 벽에서 0.8 m 이상 띄워 주세요.`;
    if (Math.max(Math.abs(x), Math.abs(y)) < 1)
      return `${index + 1}번 테이블이 출발대와 너무 가깝습니다.`;
    if (
      tables
        .slice(0, index)
        .some((other) => Math.max(Math.abs(x - other.x), Math.abs(y - other.y)) < 1.8 - 1e-9)
    )
      return `${index + 1}번 테이블 주변에 0.8 m 이상 통로를 확보하세요.`;
  }
}

// 크기를 바꾸면 배치 가능한 열과 행을 계산하고, 원하는 수만큼 고르게 선택한다.
function positions(length) {
  const edge = Math.floor((length / 2 - 1.3) * 10 + 1e-7) / 10;
  const count = Math.floor((2 * edge) / 1.8 + 1e-7) + 1;
  return Array.from({ length: count }, (_, i) =>
    count === 1 ? 0 : snap(-edge + (2 * edge * i) / (count - 1)),
  );
}
function arrange(width, height, count) {
  const cells = positions(height)
    .reverse()
    .flatMap((y) => positions(width).map((x) => ({ x, y })))
    .filter(({ x, y }) => Math.max(Math.abs(x), Math.abs(y)) >= 1);
  const chosen = [];
  while (cells.length && chosen.length < count) {
    const distance = (point) =>
      Math.min(
        ...[{ x: 0, y: 0 }, ...chosen].map((other) => Math.hypot(point.x - other.x, point.y - other.y)),
      );
    cells.sort((first, second) => distance(second) - distance(first));
    chosen.push(cells.shift());
  }
  return chosen.sort((first, second) => second.y - first.y || first.x - second.x);
}

export function setupRestaurant(getLayout, apply) {
  const dialog = element("restaurant"),
    editor = element("editor"),
    map = element("floor");
  const fields = editor.elements,
    hint = element("editor-hint");
  let draft, scale, selected, drag;
  function render() {
    scale = Math.min(455 / draft.width, 300 / draft.height);
    const { floor, tables } = floorDrawing(draft, scale, selected);
    map.innerHTML = `<g transform="translate(260 176)">${floor}
    <text text-anchor="middle" y="4" fill="#00685c" font-size="11">출발</text>${tables}</g>`;
    const problem = !editor.checkValidity()
      ? "입력 범위를 확인하세요."
      : layoutProblem(draft) ||
        (draft.tables.length !== fields.count.valueAsNumber
          ? `현재 균등 배치는 최대 ${draft.tables.length}개입니다. 크기나 수량을 조정하세요.`
          : "");
    const table = draft.tables[selected];
    hint.textContent =
      problem ||
      (table
        ? `${selected + 1}번 테이블 · (${table.x}, ${table.y}) m · 방향키로 0.1 m씩 이동`
        : "테이블을 드래그하거나 선택한 뒤 방향키로 이동하세요.");
    hint.classList.toggle("problem", Boolean(problem));
    editor.querySelector(".primary").disabled = Boolean(problem);
  }
  element("edit-layout").onclick = () => {
    draft = structuredClone(getLayout());
    selected = -1;
    drag = null;
    fields.width.value = draft.width;
    fields.height.value = draft.height;
    fields.count.value = draft.tables.length;
    render();
    dialog.showModal();
  };
  function arrangeDraft() {
    if (editor.checkValidity()) {
      const width = fields.width.valueAsNumber,
        height = fields.height.valueAsNumber;
      draft = { width, height, tables: arrange(width, height, fields.count.valueAsNumber) };
      selected = -1;
    }
    render();
  }
  editor.oninput = arrangeDraft;
  element("arrange").onclick = arrangeDraft;
  const pointer = (event) =>
    new DOMPoint(event.clientX, event.clientY).matrixTransform(map.getScreenCTM().inverse());
  function move(x, y) {
    const clamp = (value, size) => snap(Math.max(-size / 2 + 0.5, Math.min(size / 2 - 0.5, value)));
    draft.tables[selected] = { x: clamp(x, draft.width), y: clamp(y, draft.height) };
    render();
  }
  map.onpointerdown = (event) => {
    const item = event.target.closest("[data-table]");
    if (!item) return;
    selected = Number(item.dataset.table);
    const table = draft.tables[selected],
      point = pointer(event);
    drag = { x: point.x - table.x * scale, y: point.y + table.y * scale };
    map.setPointerCapture(event.pointerId);
    render();
  };
  map.onpointermove = (event) => {
    if (!drag) return;
    const point = pointer(event);
    move((point.x - drag.x) / scale, (drag.y - point.y) / scale);
  };
  map.onlostpointercapture = () => (drag = null);
  editor.onkeydown = (event) => {
    const offset = {
      ArrowLeft: [-0.1, 0],
      ArrowRight: [0.1, 0],
      ArrowDown: [0, -0.1],
      ArrowUp: [0, 0.1],
    }[event.key];
    if (!offset || selected < 0 || event.target.matches("input")) return;
    event.preventDefault();
    const table = draft.tables[selected];
    move(table.x + offset[0], table.y + offset[1]);
  };
  element("cancel-layout").onclick = () => dialog.close();
  editor.onsubmit = (event) => {
    event.preventDefault();
    if (editor.querySelector(".primary").disabled) return;
    dialog.close();
    apply(draft);
  };
}
