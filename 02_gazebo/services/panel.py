"""관절 수동 조작과 자동 이송 검증 창. 결과는 이번 실행 동안 화면에만 둔다."""
import json
import time
from dataclasses import asdict
from pathlib import Path
from uuid import uuid4

import rclpy
from PyQt5.QtCore import Qt, QTimer
from PyQt5.QtGui import QColor
from PyQt5.QtWidgets import (
    QApplication, QGridLayout, QHBoxLayout, QHeaderView, QLabel, QPushButton, QSpinBox,
    QTableWidget, QTableWidgetItem, QTabWidget, QVBoxLayout, QWidget,
)
from std_msgs.msg import String

from automation.plan import INPUT_RANGES, Settings
from services.manual import ManualControl


class ControlPanel(QTabWidget):
    def __init__(self, node):
        super().__init__()
        self.setWindowFlags(Qt.FramelessWindowHint)
        screen = QApplication.primaryScreen().geometry()
        self.setGeometry(screen.width() - 420, 0, 420, screen.height())
        self.setStyleSheet(Path("config/manual.qss").read_text(encoding="utf-8"))
        self.publisher = node.create_publisher(String, "/workcell/start", 1)
        node.create_subscription(String, "/workcell/events", self.receive, 20)
        self.fields = {}
        self.editors = []
        self.pending = None
        self.last_seen = self.sent_at = 0
        self.ready = self.active = False
        self.results = []
        self.addTab(self.automatic_panel(), "자동 이송 검증")
        self.manual = ManualControl(node)
        self.addTab(self.manual, "관절 수동 조작")
        # 두 탭은 하나의 ROS 노드를 공유한다. 탭을 바꿔도 상태와 결과를 수신한다.
        self.timer = QTimer(self)
        self.timer.timeout.connect(self.refresh)
        self.timer.start(50)

    def automatic_panel(self):
        page = QWidget()
        layout = QVBoxLayout(page)
        layout.setContentsMargins(22, 12, 22, 18)
        layout.setSpacing(10)
        layout.addWidget(QLabel("UR5e    /    PICK AND PLACE", objectName="model"))
        self.status = QLabel("시뮬레이터 연결 대기", objectName="status")
        layout.addWidget(self.status)

        # 모든 좌표는 작업대 기준 mm다. 범위는 터미널과 같은 정의에서 읽는다.
        grid = QGridLayout()
        defaults = asdict(Settings())
        for column, name in enumerate(("위치 (mm)", "X", "Y")):
            grid.addWidget(QLabel(name, objectName="caption"), 0, column, Qt.AlignCenter if column else Qt.AlignLeft)
        for row, (label, keys) in enumerate((
                ("●  출발", ("pick_x", "pick_y")),
                ("●  도착", ("place_x", "place_y")),
                ("검증 조건", ("grip_width", "repeats"))), 1):
            heading = QLabel(label)
            if row < 3:
                heading.setStyleSheet("color: " + ("#86bfff" if row == 1 else "#64ddbc"))
            grid.addWidget(heading, row, 0)
            if row == 3:
                for column, title in enumerate(("닫힘 목표", "반복 횟수"), 1):
                    grid.addWidget(QLabel(title, objectName="caption"), 3, column, Qt.AlignCenter)
                row = 4
            for column, key in enumerate(keys, 1):
                field = QSpinBox()
                field.setRange(*INPUT_RANGES[key])
                field.setAlignment(Qt.AlignCenter)
                field.setValue(defaults[key])
                field.setSingleStep(5 if row < 3 else 1)
                field.setSuffix({"grip_width": " mm", "repeats": " 회"}.get(key, ""))
                field.setMinimumHeight(34)
                field.setToolTip(f"{field.minimum()} ~ {field.maximum()}")
                self.fields[key] = field
                # 원격 화면에서도 ±가 선명하게 보이도록 입력란 양옆에 둘 다 표시한다.
                field.setButtonSymbols(QSpinBox.NoButtons)
                editor = QWidget()
                controls = QHBoxLayout(editor)
                controls.setContentsMargins(0, 0, 0, 0)
                controls.setSpacing(2)
                for symbol, change in (("−", field.stepDown), ("+", field.stepUp)):
                    button = QPushButton(symbol, objectName="step")
                    button.setFixedSize(24, 34)
                    button.clicked.connect(change)
                    button.clicked.connect(field.lineEdit().deselect)
                    controls.addWidget(button)
                controls.insertWidget(1, field)
                self.editors.append(editor)
                grid.addWidget(editor, row, column)
        layout.addLayout(grid)
        layout.addWidget(QLabel("부품 폭 40 mm   ·   회차마다 출발 위치 초기화", objectName="caption"))
        self.start = QPushButton("이송 검증 시작", objectName="execute")
        self.start.setFixedHeight(44)
        self.start.setEnabled(False)
        self.start.clicked.connect(self.submit)
        layout.addWidget(self.start)

        self.position = QLabel("부품 위치 수신 대기")
        layout.addWidget(self.position)
        layout.addWidget(QLabel("상승 ≥ 175 mm    ·    최종 위치 오차 ≤ 5 mm", objectName="caption"))
        self.table = QTableWidget(0, 5)
        self.table.setHorizontalHeaderLabels(["회차", "결과", "상승 mm", "오차 mm", "시간 s"])
        self.table.verticalHeader().hide()
        self.table.horizontalHeader().setSectionResizeMode(QHeaderView.Stretch)
        self.table.horizontalHeader().setSectionResizeMode(0, QHeaderView.ResizeToContents)
        self.table.setSelectionBehavior(QTableWidget.SelectRows)
        self.table.setEditTriggers(QTableWidget.NoEditTriggers)
        self.table.currentCellChanged.connect(self.details)
        layout.addWidget(self.table, 1)
        self.note = QLabel("회차를 선택하면 판정 근거가 표시됩니다.", objectName="caption")
        self.note.setMinimumHeight(39)
        self.note.setWordWrap(True)
        layout.addWidget(self.note)
        return page

    def submit(self):
        self.pending = uuid4().hex
        self.sent_at = time.monotonic()
        settings = {key: field.value() for key, field in self.fields.items()}
        self.publisher.publish(String(data=json.dumps({"token": self.pending, "settings": settings})))
        self.start.setEnabled(False)

    def receive(self, message):
        data = json.loads(message.data)
        event = data["event"]
        if event == "rejected":
            if data["token"] == self.pending:
                self.pending = None
                self.note.setText(data["reason"])
            return
        self.last_seen = time.monotonic()
        was_active, self.active = self.active, data["active"]
        if event == "start" or (self.active and not was_active):
            self.pending = None
            self.results.clear()
            self.table.setRowCount(0)
            self.note.setText("실제 부품과 손가락 위치를 측정하고 있습니다.")
            for key, value in data["settings"].items():
                self.fields[key].setValue(value)
        if event == "state":
            self.ready = data["ready"]
            if self.ready:
                x, y, z = data["part"]
                self.position.setText(f"부품 (mm)    X {x:.1f}    Y {y:.1f}    Z {z:.1f}")
            if not self.active and not self.results and self.ready:
                self.status.setText("●  실행 준비 완료")
        if self.active:
            self.status.setText(f"{data['number']} / {data['total']}회    ·    {data['stage']}")
        if event == "result":
            self.add_result(data)
        if was_active and not self.active:
            # 실제 복귀 자세로 수동 탭도 동기화한다.
            self.manual.sent_target = None
            if self.manual.current is not None:
                self.manual.set_inputs(self.manual.current)
            passed = sum(row["result"] == "PASS" for row in self.results)
            failed = sum(row["result"] == "FAIL" for row in self.results)
            incomplete = len(self.results) - passed - failed
            self.status.setText(f"통과 {passed}회    실패 {failed}회    미완료 {incomplete}회")

    def add_result(self, data):
        metrics = data["metrics"]
        row = self.table.rowCount()
        self.results.append(data)
        self.table.insertRow(row)
        values = [str(data["number"]), {"INCOMPLETE": "미완료"}.get(data["result"], data["result"])]
        for key in ("lift_mm", "error_mm", "duration_s"):
            values.append(f"{metrics[key]:.2f}" if key in metrics else "—")
        for column, value in enumerate(values):
            item = QTableWidgetItem(value)
            item.setTextAlignment(Qt.AlignCenter)
            if column == 1:
                item.setForeground(QColor("#75edd4" if value == "PASS" else "#ffac83"))
            self.table.setItem(row, column, item)
        self.table.setCurrentCell(row, 0)
        self.table.scrollToBottom()

    def details(self, row, *_):
        if row < 0 or row >= len(self.results):
            return
        data = self.results[row]
        metrics = data["metrics"]
        reason = data["reason"] or (
            f"파지 폭 {metrics['gap_mm']:.1f} mm · 이송 중 최소 상승 {metrics['minimum_lift_mm']:.1f} mm"
            f"\n복귀 최대 각도 오차 {metrics['home_error_deg']:.3f}°")
        if data["reason"] and "gap_mm" in metrics:
            reason += f"\n실측 파지 폭 {metrics['gap_mm']:.1f} mm"
        self.note.setText(reason)

    def refresh(self):
        connected = self.ready and time.monotonic() - self.last_seen < 2
        if self.pending and time.monotonic() - self.sent_at > 5:
            self.pending = None
            self.note.setText("실행 요청에 대한 응답이 없습니다.")
        if not connected:
            self.status.setText("시뮬레이터 연결 대기")
            self.position.setText("부품 위치 수신 대기")
        idle = not self.active and not self.pending
        self.manual.refresh(connected and idle)
        if self.active:
            self.manual.status.setText("자동 이송 중 · 수동 명령 잠금")
        for editor in self.editors:
            editor.setEnabled(idle)
        self.start.setEnabled(connected and idle and self.publisher.get_subscription_count() > 0)


if __name__ == "__main__":
    rclpy.init()
    application = QApplication([])
    node = rclpy.create_node("workcell_panel")
    panel = ControlPanel(node)
    panel.show()
    application.exec()
    node.destroy_node()
    rclpy.shutdown()
