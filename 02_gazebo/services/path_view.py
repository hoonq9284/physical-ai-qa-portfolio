"""이송 후보를 비교하고 실행을 요청한다. 실제 이송의 판정은 시뮬레이터에서 받는다."""
from PyQt5.QtCore import QPointF, QRectF, Qt, QTimer, pyqtSignal
from PyQt5.QtGui import QColor, QFont, QPainter, QPen
from PyQt5.QtWidgets import (QButtonGroup, QGridLayout, QHBoxLayout, QLabel, QPushButton,
                             QSlider, QSpinBox, QVBoxLayout, QWidget)

from automation.plan import FENCE_LIMITS, HEIGHT_MARGIN
from services.number_input import with_step_buttons

CLEAR = "#65e4d2"
COLLISION = "#ff8189"
PART = "#ffab54"


def path_name(increase):
    return f"+{increase} mm" if increase else "기본 경로"


class PathCanvas(QWidget):
    """그리퍼와 펜스의 높이를 비교하는 측면 개념도와 두 검사의 표본별 결과."""
    def __init__(self):
        super().__init__()
        self.path = None
        self.message = "계획 환경을 준비하고 있습니다."

    def paintEvent(self, event):
        painter = QPainter(self)
        painter.setRenderHint(QPainter.Antialiasing)
        painter.fillRect(self.rect(), QColor("#091422"))

        def label(left, top, text, color="#c6dbed", size=11, bold=False):
            painter.setPen(QColor(color))
            painter.setFont(QFont("NanumGothic", size, QFont.Bold if bold else QFont.Normal))
            painter.drawText(QPointF(left, top), text)

        if not self.path:
            label(32, 52, self.message)
            return

        from automation.path_check import FENCE_CENTER_Y, FENCE_THICKNESS, FINGER_HEIGHT, PART_HEIGHT, PART_WIDTH
        width, height = self.width(), self.height()
        sample = self.path.samples[self.index]
        base = height - 168
        label(34, 39, "이송 경로    /    " + path_name(self.path.increase), "#f0f6ff", 15, True)
        label(width - 353, 38, "측면 개념도    ·    작업대 기준 높이 (mm)")
        # 세로 위치는 순기구학으로 구한 높이다. 가로 폭은 구분하기 쉽게 단순화한다.
        scale = (base - 70) / 425
        horizontal = (width - 190) / 425

        def position(center_y):
            return 95 + (196 - center_y) * horizontal

        def level(millimeters):
            return base - millimeters * scale

        def block(center_y, bottom, breadth, length, color):
            painter.fillRect(QRectF(position(center_y) - breadth * horizontal / 2,
                                    level(bottom + length), breadth * horizontal, length * scale),
                             QColor(color))

        for mark in range(0, 401, 50):
            painter.setPen(QPen(QColor("#20334b"), 1))
            painter.drawLine(QPointF(82, level(mark)), QPointF(width - 30, level(mark)))
            label(36, level(mark) + 5, str(mark), "#8ea7c0", 10)
        block(FENCE_CENTER_Y, 0, FENCE_THICKNESS, self.fence, "#859ab6")
        label(position(FENCE_CENTER_Y) + 20, base - 21, f"펜스  {self.fence} mm")
        block(sample.center_y, sample.part_bottom, PART_WIDTH, PART_HEIGHT, PART)
        for side in (-1, 1):
            block(sample.center_y + side * (PART_WIDTH / 2 + 6), sample.finger_bottom, 12, FINGER_HEIGHT, CLEAR)
        block(sample.center_y, sample.finger_bottom + FINGER_HEIGHT, 81, 39, "#40768d")
        # 펜스 상단선을 마지막에 그려 몇 mm만큼 겹치는 상황도 보이게 한다.
        painter.setPen(QPen(QColor("#c7d9ef"), 1, Qt.DashLine))
        painter.drawLine(QPointF(82, level(self.fence)), QPointF(width - 30, level(self.fence)))
        color = COLLISION if sample.loaded_collision else CLEAR
        if sample.loaded_collision:
            painter.setPen(QPen(QColor(color), 3))
            painter.drawLine(QPointF(position(FENCE_CENTER_Y - FENCE_THICKNESS/2), level(self.fence)),
                             QPointF(position(FENCE_CENTER_Y + FENCE_THICKNESS/2), level(self.fence)))
        label(96, base - 21, "현재 자세    " + ("충돌" if sample.loaded_collision else "통과"), color, 12, True)

        # 각 표본의 충돌 여부를 따로 표시한다. 빨간 구간 양끝 사이를 임의로 채우지 않는다.
        left, right = 158, width - 47
        step = (right - left) / len(self.path.samples)
        painter.setRenderHint(QPainter.Antialiasing, False)
        for row, (title, attribute) in enumerate((("로봇만", "robot_collision"), ("부품 포함", "loaded_collision"))):
            top = base + 42 + row * 36
            label(36, top + 14, title)
            for index, point in enumerate(self.path.samples):
                color = COLLISION if getattr(point, attribute) else "#279f94"
                painter.fillRect(QRectF(left + index * step, top, step + 0.2, 15), QColor(color))
        cursor = left + (self.index + 0.5) * step
        painter.fillRect(QRectF(cursor - 1, base + 35, 2, 65), QColor("#ffffff"))
        label(left, base + 123, "출발   0%")
        label((left + right) / 2 - 29, base + 123, "중간   50%")
        label(right - 85, base + 123, "도착   100%")
        label(36, base + 151, "청록   통과", CLEAR, 10)
        label(146, base + 151, "빨강   충돌", COLLISION, 10)
        label(256, base + 151, "흰 선   선택한 자세", size=10)


class PathPanel(QWidget):
    view_changed = pyqtSignal()

    def __init__(self):
        super().__init__()
        self.canvas = PathCanvas()
        self.candidates = ()
        self.running = False
        self.requested = False
        self.chosen = ""
        layout = QVBoxLayout(self)
        layout.setContentsMargins(18, 12, 18, 12)
        layout.setSpacing(7)
        layout.addWidget(QLabel("MOVEIT 2    /    PLANNING SCENE", objectName="model"))
        layout.addWidget(QLabel("이송 전 충돌 검사", objectName="title"))
        layout.addWidget(QLabel("출발 (492, 133) → 도착 (520, −170) mm   ·   부품 30°", objectName="caption"))
        inputs = QHBoxLayout()
        inputs.addWidget(QLabel("펜스 높이"))
        self.fence = QSpinBox()
        self.fence.setRange(*FENCE_LIMITS)
        self.fence.setSingleStep(5)
        self.fence.setSuffix(" mm")
        self.fence.setAlignment(Qt.AlignCenter)
        self.fence.setValue(190)
        self.editor = with_step_buttons(self.fence)
        inputs.addWidget(self.editor, 1)
        layout.addLayout(inputs)
        self.status = QLabel("검사 준비 중", objectName="status")
        layout.addWidget(self.status)
        self.rows = QGridLayout()
        for column, title in enumerate(("이송 높이", "로봇만", "부품 포함")):
            self.rows.addWidget(QLabel(title, objectName="caption"), 0, column, Qt.AlignCenter)
            self.rows.setColumnStretch(column, 1)
        self.group = QButtonGroup(self)
        self.results = []
        layout.addLayout(self.rows)
        layout.addSpacing(3)
        self.progress = QLabel()
        layout.addWidget(self.progress)
        self.slider = QSlider(Qt.Horizontal)
        self.slider.setEnabled(False)
        layout.addWidget(self.slider)
        self.heights = QLabel(objectName="observation")
        layout.addWidget(self.heights)
        self.detail = QLabel()
        layout.addWidget(self.detail)
        layout.addWidget(QLabel(f"실행 시 펜스에 {HEIGHT_MARGIN} mm 여유를 더해 전 단계를 검사합니다.", objectName="caption"))
        layout.addStretch()
        self.execute = QPushButton("Gazebo 자동 계획 및 이송", objectName="execute")
        self.execute.setFixedHeight(40)
        self.execute.setEnabled(False)
        layout.addWidget(self.execute)
        self.outcome = QLabel(objectName="caption")
        self.outcome.setWordWrap(True)
        self.outcome.setMinimumHeight(40)
        layout.addWidget(self.outcome)
        self.fence.valueChanged.connect(self.inspect)
        self.slider.valueChanged.connect(self.show_sample)
        self.group.idClicked.connect(self.show_sample)

    def showEvent(self, event):
        super().showEvent(event)
        if not self.candidates:
            # 사용자가 이 탭을 열 때만 MoveIt과 충돌 메시를 불러온다.
            QTimer.singleShot(0, self.inspect)

    def add_row(self, index, path):
        button = QPushButton(path_name(path.increase), objectName="cameraMode")
        button.setCheckable(True)
        self.group.addButton(button, index)
        button.setChecked(index == 0)
        self.rows.addWidget(button, index + 1, 0)
        cells = (QLabel(), QLabel())
        self.results.append(cells)
        for column, cell in enumerate(cells, 1):
            self.rows.addWidget(cell, index + 1, column, Qt.AlignCenter)

    def inspect(self):
        self.outcome.setText("선택한 행은 비교용입니다. 자동 계획에서 통과하는 경로가 없으면 "
                             "관절 명령을 보내지 않습니다.")
        try:
            from automation.path_check import inspect_paths, select_candidate
            self.candidates = inspect_paths(self.fence.value())
        except Exception as error:
            # 환경 생성에 실패한 경우 이전 높이의 판정을 절대 재사용하지 않는다.
            self.candidates = ()
            self.canvas.path = None
            self.canvas.message = "계획 환경을 확인하세요."
            self.status.setText("검사 보류 · 오류 내용은 마우스를 올려 확인하세요.")
            self.status.setToolTip(str(error))
            self.slider.setEnabled(False)
            for label in (self.progress, self.heights, self.detail):
                label.clear()
            for robot, loaded in self.results:
                robot.clear()
                loaded.clear()
            self.canvas.update()
            print(f"MoveIt 2 planning scene error: {error}", flush=True)
            return
        self.status.setToolTip("")
        choice = select_candidate(self.candidates)
        self.status.setText("미리보기   ·   부품 포함 시 첫 통과 경로    " + path_name(choice.increase)
                            if choice else "미리보기   ·   부품 포함 시 세 경로 모두 충돌")
        self.status.setStyleSheet("" if choice else "color: #ffbdc2; background: #502b3b;")
        for index, path in enumerate(self.candidates):
            if index >= len(self.results):
                self.add_row(index, path)
            for label, hit in zip(self.results[index], (path.robot_collision, path.loaded_collision)):
                label.setText("충돌" if hit else "통과")
                label.setStyleSheet("color: " + (COLLISION if hit else CLEAR))
        if not self.slider.isEnabled():
            self.slider.setRange(0, len(self.candidates[0].samples) - 1)
            self.slider.setValue(self.slider.maximum() // 2)
            self.slider.setEnabled(True)
        self.show_sample()

    def update_controls(self, available):
        self.execute.setEnabled(available and bool(self.candidates))
        self.editor.setEnabled(available)
        self.slider.setEnabled(bool(self.candidates) and not self.running)
        for button in self.group.buttons():
            button.setEnabled(not self.running)

    def observe_execution(self, data):
        """선택한 미리보기 행과 실행기가 결정한 실제 이송 높이를 구분한다."""
        event = data["event"]
        if event == "end":
            if self.running:
                self.running = False
                self.view_changed.emit()
            return
        height = data.get("settings", {}).get("fence_height")
        if not height:
            return
        if event == "start" or (data["active"] and not self.running):
            self.requested = False
            self.running = True
            self.chosen = ""
            self.fence.setValue(height)
            self.view_changed.emit()
        if event == "measurement" and "planning" in data:
            increase = data["planning"]["selected_increase_mm"]
            if increase is not None:
                self.chosen = path_name(increase)
                # 실행 결과 옆에 이전에 선택한 다른 경로의 충돌 표시가 남지 않게 한다.
                for index, path in enumerate(self.candidates):
                    if path.increase == increase:
                        self.group.button(index).setChecked(True)
                        self.slider.setValue(self.slider.maximum() // 2)
                        self.show_sample()
                        break
        if event == "result":
            metrics = data["metrics"]
            crossing = metrics.get("planning", {}).get("measured_clearance_mm")
            summary = f"{data['result']}   ·   펜스 {height} mm   ·   관절 명령 {metrics['command_count']}건"
            if data["result"] == "PASS" and crossing is not None:
                detail = f"{self.chosen}   ·   펜스 위 {crossing:.2f} mm   ·   배치 오차 {metrics['error_mm']:.2f} mm"
            elif data["result"] == "BLOCKED":
                stages = dict.fromkeys(row["blocked_stage"] for row in metrics["planning"]["candidates"])
                detail = f"{' · '.join(stages)} 단계에서 충돌 예상   ·   전 후보 제외"
            else:
                detail = data.get("reason") or data.get("recovery_reason") or ""
            self.outcome.setText(f"{summary}\n{detail}")
        elif event in ("start", "state", "measurement"):
            self.outcome.setText(f"펜스 {height} mm    {self.chosen}    ·    {data['stage']}")

    def show_sample(self):
        if not self.candidates:
            return
        path = self.candidates[self.group.checkedId()]
        index = self.slider.value()
        point = path.samples[index]
        fence = self.fence.value()
        self.canvas.path, self.canvas.index, self.canvas.fence = path, index, fence
        self.canvas.update()
        self.progress.setText(f"미리보기   {index / self.slider.maximum():.1%}    ·    {index + 1} / {len(path.samples)}")
        self.heights.setText(f"손가락 끝    {point.finger_bottom:.2f} mm     (차이 {point.finger_bottom - fence:+.2f} mm)\n"
                             f"부품 밑면    {point.part_bottom:.2f} mm     (차이 {point.part_bottom - fence:+.2f} mm)")
        self.detail.setText(f"부품 포함 시 전체 {len(path.samples)}개 자세 중 "
                            f"{sum(sample.loaded_collision for sample in path.samples)}개에서 충돌")
