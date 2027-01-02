"""관절 수동 조작과 자동 이송 검증 창. 결과는 이번 실행 동안 화면에만 둔다."""
import json
import os
import time
from pathlib import Path
from uuid import uuid4

import rclpy
from PyQt5.QtCore import QLocale, Qt, QTimer
from PyQt5.QtGui import QColor, QWindow
from PyQt5.QtWidgets import (
    QApplication, QGridLayout, QHBoxLayout, QHeaderView, QLabel, QPushButton, QSpinBox, QDoubleSpinBox,
    QShortcut, QSplitter, QStackedWidget, QTableWidget, QTableWidgetItem, QTabWidget, QVBoxLayout, QWidget,
)
from std_msgs.msg import String

from automation.plan import DECIMAL_FIELDS, INPUT_RANGES, Settings
from services.execution_log import ExecutionLog
from services.manual import ManualControl
from services.number_input import with_step_buttons
from services.depth import DepthPanel
from services.cloud_view import CloudPanel
from services.rotation_view import RotationPanel
from services.path_view import PathPanel
from services.conveyor_view import ConveyorPanel


class ControlPanel(QTabWidget):
    def __init__(self, node, execution_log):
        super().__init__()
        self.execution_log = execution_log
        self.setFixedWidth(580)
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
        self.addTab(DepthPanel(node), "깊이 카메라")
        self.cloud = CloudPanel()
        self.addTab(self.cloud, "포인트 클라우드")
        self.rotation = RotationPanel()
        self.addTab(self.rotation, "회전 검증")
        self.paths = PathPanel()
        self.paths.execute.clicked.connect(self.submit_path)
        self.addTab(self.paths, "경로 검증")
        self.conveyor = ConveyorPanel()
        self.conveyor.execute.clicked.connect(lambda: self.send_settings(self.conveyor.settings()))
        self.addTab(self.conveyor, "컨베이어")
        # 탭을 바꿔도 자동 이송의 상태와 결과를 수신한다.
        self.timer = QTimer(self)
        self.timer.timeout.connect(self.refresh)
        self.timer.start(50)

    def automatic_panel(self):
        page = QWidget()
        layout = QVBoxLayout(page)
        layout.setContentsMargins(20, 10, 20, 10)
        layout.setSpacing(6)
        layout.addWidget(QLabel("UR5e    /    PICK AND PLACE", objectName="model"))
        self.status = QLabel("시뮬레이터 연결 대기", objectName="status")
        layout.addWidget(self.status)

        # 출발 좌표와 각도는 실습용 부품을 놓는 값이다. 비전 모드의 파지 목표는 촬영 후 결정한다.
        mode = QHBoxLayout()
        self.fixed_mode = QPushButton("지정 좌표", objectName="cameraMode")
        self.vision_mode = QPushButton("비전 기반 파지", objectName="cameraMode")
        self.vision_mode.setToolTip("주황색 부품을 촬영해 측정한 중심과 회전각으로 접근합니다.")
        for button in (self.fixed_mode, self.vision_mode):
            button.setCheckable(True)
            button.setAutoExclusive(True)
            mode.addWidget(button)
        self.fixed_mode.setChecked(True)
        mode.addSpacing(6)
        mode.addWidget(QLabel("부품 각도", objectName="caption"))
        self.angle_editor = self.editor("part_angle", 5, "°")
        self.last_vision_angle = 30
        self.angle_editor.setEnabled(False)
        mode.addWidget(self.angle_editor)
        layout.addLayout(mode)

        # 화면과 터미널은 같은 범위와 기본값을 사용한다. 시간은 9단계 중 이송에만 적용한다.
        grid = QGridLayout()
        grid.setVerticalSpacing(5)
        for column, name in enumerate(("위치 (mm)", "X", "Y")):
            grid.addWidget(QLabel(name, objectName="caption"), 0, column, Qt.AlignCenter if column else Qt.AlignLeft)
        for row, label, keys, color in (
                (1, "●  출발", ("pick_x", "pick_y"), "#86bfff"),
                (2, "●  도착", ("place_x", "place_y"), "#64ddbc")):
            heading = QLabel(label)
            heading.setStyleSheet("color: " + color)
            grid.addWidget(heading, row, 0)
            for column, key in enumerate(keys, 1):
                grid.addWidget(self.editor(key, 5), row, column)
        layout.addLayout(grid)
        # 파지력을 직접 명령하지 않는 위치 제어 방식이다. 힘의 이론값은 조작부와 구분한다.
        conditions = QGridLayout()
        conditions.setVerticalSpacing(5)
        for index, (key, title, step, unit) in enumerate((
                ("grip_width", "닫힘 목표", 1, " mm"),
                ("transfer_seconds", "이송 시간", 0.1, " s"),
                ("repeats", "반복 횟수", 1, " 회"),
                ("mass_grams", "부품 질량", 50, " g"),
                ("friction_coefficient", "마찰계수", 0.1, ""))):
            row, column = divmod(index, 3)
            conditions.setColumnStretch(column, 1)
            conditions.addWidget(QLabel(title, objectName="caption"), row*2, column, Qt.AlignCenter)
            conditions.addWidget(self.editor(key, step, unit), row*2+1, column)
        conditions.addWidget(QLabel("최소 파지력 (이론)", objectName="caption"), 2, 2, Qt.AlignCenter)
        self.force = QLabel(objectName="value")
        self.force.setToolTip("정지한 부품에 필요한 양쪽 힘의 합 = 질량(kg) × 9.81 ÷ 마찰계수. 실제 힘의 명령이나 측정값이 아닙니다.")
        conditions.addWidget(self.force, 3, 2, Qt.AlignCenter)
        for key in ("mass_grams", "friction_coefficient"):
            self.fields[key].valueChanged.connect(self.update_force)
        self.update_force()
        layout.addLayout(conditions)
        self.hint = QLabel("부품 폭 40 mm   ·   입력한 출발 좌표로 접근합니다.", objectName="caption")
        self.vision_mode.toggled.connect(self.configure_mode)
        layout.addWidget(self.hint)
        self.start = QPushButton("이송 검증 시작", objectName="execute")
        self.start.setFixedHeight(44)
        self.start.setEnabled(False)
        self.start.clicked.connect(self.submit)
        layout.addWidget(self.start)

        self.position = QLabel("부품 위치 수신 대기")
        layout.addWidget(self.position)
        self.observation = QLabel(objectName="observation")
        self.observation.hide()
        layout.addWidget(self.observation)
        layout.addWidget(QLabel("상승 ≥ 175 mm    ·    최종 위치 오차 ≤ 5 mm", objectName="caption"))
        self.table = QTableWidget(0, 5)
        self.table.setMinimumHeight(100)
        self.table.setHorizontalHeaderLabels(["회차", "결과", "상승 mm", "오차 mm", "전체 s"])
        self.table.verticalHeader().hide()
        self.table.horizontalHeader().setSectionResizeMode(QHeaderView.Stretch)
        self.table.horizontalHeader().setSectionResizeMode(0, QHeaderView.ResizeToContents)
        self.table.setSelectionBehavior(QTableWidget.SelectRows)
        self.table.setEditTriggers(QTableWidget.NoEditTriggers)
        self.table.currentCellChanged.connect(self.details)
        # 자동 선택은 최신 판정만 보여 준다. 사용자가 직접 행을 눌렀을 때만 로그를 좁힌다.
        self.table.cellClicked.connect(self.select_round)
        self.table.setSelectionMode(QTableWidget.SingleSelection)
        layout.addWidget(self.table, 1)
        self.note = QLabel("회차를 선택하면 판정 근거가 표시됩니다.", objectName="caption")
        self.note.setMinimumHeight(62)
        self.note.setWordWrap(True)
        self.note.setToolTip("이송 중 최대 상대 오차는 그리퍼 중심에서 아래로 15 mm인 기준점과 부품 중심 사이의 최대 거리입니다.")
        layout.addWidget(self.note)
        return page

    def editor(self, key, step, unit=""):
        """원격 화면에서 직접 입력하거나 좌우 버튼으로 조건 하나를 조정한다."""
        field = QDoubleSpinBox() if key in DECIMAL_FIELDS else QSpinBox()
        if key in DECIMAL_FIELDS:
            field.setDecimals(DECIMAL_FIELDS[key])
        field.setLocale(QLocale.c())
        field.setRange(*INPUT_RANGES[key])
        field.setAlignment(Qt.AlignCenter)
        field.setValue(getattr(Settings(), key))
        field.setSingleStep(step)
        field.setSuffix(unit)
        field.setMinimumHeight(34)
        self.fields[key] = field
        editor = with_step_buttons(field)
        self.editors.append(editor)
        return editor

    def configure_mode(self, enabled):
        """지정 좌표는 항상 0°다. 비전 모드로 돌아오면 직전 실습 각도를 불러온다."""
        if not enabled:
            self.last_vision_angle = self.fields["part_angle"].value()
        self.fields["part_angle"].setValue(self.last_vision_angle if enabled else 0)
        self.angle_editor.setEnabled(enabled and not self.active and not self.pending)
        self.hint.setText("출발 좌표와 각도로 부품을 놓고 카메라로 파지 목표를 찾습니다."
                          if enabled else "부품 폭 40 mm   ·   입력한 출발 좌표로 접근합니다.")

    def update_force(self):
        settings = Settings(mass_grams=self.fields["mass_grams"].value(),
                            friction_coefficient=self.fields["friction_coefficient"].value())
        self.force.setText(f"≈ {settings.minimum_static_force_newtons:.2f} N")

    def submit(self):
        settings = {key: field.value() for key, field in self.fields.items()}
        settings["vision_guided"] = self.vision_mode.isChecked()
        self.send_settings(settings)

    def submit_path(self):
        # 경로 검증과 같은 고정 시험 조건을 사용한다. 후보를 선택하는 책임은 실행기에 있다.
        self.paths.requested = True
        self.send_settings(dict(vision_guided=True, part_angle=30, fence_height=self.paths.fence.value()))

    def send_settings(self, settings):
        self.pending = uuid4().hex
        self.sent_at = time.monotonic()
        self.publisher.publish(String(data=json.dumps({"token": self.pending, "settings": settings})))
        self.start.setEnabled(False)
        self.paths.update_controls(False)
        self.conveyor.update_controls(False)

    def receive(self, message):
        data = json.loads(message.data)
        event = data["event"]
        if event == "start" or (data.get("active") and not self.active):
            self.execution_log.reset()
            self.results.clear()
            self.table.setRowCount(0)
            self.note.setText("실제 부품과 손가락 위치를 측정하고 있습니다.")
            guided = data["settings"].get("vision_guided", False)
            if not data["settings"].get("conveyor_speed"):
                (self.vision_mode if guided else self.fixed_mode).setChecked(True)
                for key, value in data["settings"].items():
                    if key in self.fields:
                        self.fields[key].setValue(value)
            self.observation.setVisible(guided)
            self.observation.setText("카메라 측정 대기")
            self.observation.setToolTip("")
            self.pending = None
        self.execution_log.receive(message.data, data)
        self.paths.observe_execution(data)
        self.conveyor.observe_execution(data)
        if event == "rejected":
            if data.get("source") == "manual":
                if data["token"] == self.manual.request_token:
                    self.manual.sent_target = None
                    self.manual.deadline = 0
                    self.manual.rejection = data["reason"]
            elif self.pending and data["token"] == self.pending:
                self.pending = None
                self.note.setText(data["reason"])
                self.conveyor.reject(data["reason"])
                if self.paths.requested:
                    self.paths.outcome.setText(data["reason"])
                    self.paths.requested = False
            return
        self.last_seen = time.monotonic()
        was_active, self.active = self.active, data["active"]
        if event == "state":
            self.ready = data["ready"]
            if self.ready:
                x, y, z = data["part"]
                self.position.setText(f"부품 (mm)    X {x:.1f}    Y {y:.1f}    Z {z:.1f}")
            if not self.active and not self.results and self.ready:
                self.status.setText("●  실행 준비 완료")
        if self.active:
            self.status.setText(f"{data['number']} / {data['total']}회    ·    {data['stage']}")
        if event == "measurement" and "vision" in data and self.execution_log.selected_number is None:
            self.show_observation(data["vision"], data["number"])
        if event == "result":
            self.add_result(data)
        if was_active and not self.active:
            # 실제 복귀 자세로 수동 탭도 동기화한다.
            self.manual.sent_target = None
            if self.manual.current is not None:
                self.manual.set_inputs(self.manual.current)
            passed = sum(row["result"] == "PASS" for row in self.results)
            failed = sum(row["result"] == "FAIL" for row in self.results)
            blocked = sum(row["result"] == "BLOCKED" for row in self.results)
            incomplete = len(self.results) - passed - failed - blocked
            self.status.setText(f"통과 {passed}회    실패 {failed}회    미완료 {incomplete}회    차단 {blocked}회")

    def show_observation(self, vision, number):
        """촬영 직후와 하강 직후에 갱신하고 선택한 회차도 같은 형식으로 비교한다."""
        if not vision:
            self.observation.setText(f"{number}회 · 카메라 측정값 없음")
            self.observation.setToolTip("")
            return
        x, y, top = vision["estimated_top_mm"]
        # 179.99999°가 180.00°로 반올림되면 같은 방향인 0°로 표시한다. 로그는 원래 값이다.
        reference = round(vision["reference_angle_deg"], 1) % 360
        estimate = round(vision["estimated_angle_deg"], 2) % 180
        actual = f"{vision['actual_angle_deg']:z.2f}°" if "actual_angle_deg" in vision else "—"
        self.observation.setText(
            f"{number}회  ·  윗면 (mm)   X {x:.2f}   Y {y:.2f}   Z {top:.2f}   ·   {vision['point_count']}점\n"
            f"기준 {reference:.1f}°   추정 {estimate:.2f}°"
            f"   목표 {vision['target_angle_deg']:z.2f}°   실제 {actual}")
        self.observation.setToolTip(
            "윗면은 로봇 베이스 기준입니다. 실제 각도는 하강 후 손가락 위치로 측정합니다.\n"
            "직사각형은 180° 대칭이므로 추정각과 같은 방향 중 ±90° 이내의 목표를 씁니다.\n"
            f"목표 설정 오차 {vision['target_position_error_mm']:.2f} mm · {vision['target_angle_error_deg']:.2f}°")

    def add_result(self, data):
        metrics = data["metrics"]
        row = self.table.rowCount()
        self.results.append(data)
        self.table.insertRow(row)
        values = [str(data["number"]), {"INCOMPLETE": "미완료", "BLOCKED": "차단"}.get(data["result"], data["result"])]
        for key in ("lift_mm", "error_mm", "duration_s"):
            values.append(f"{metrics[key]:.2f}" if key in metrics else "—")
        for column, value in enumerate(values):
            item = QTableWidgetItem(value)
            item.setTextAlignment(Qt.AlignCenter)
            if column == 1:
                item.setForeground(QColor("#75edd4" if value == "PASS" else "#ffac83"))
            self.table.setItem(row, column, item)
        if self.execution_log.selected_number is None:
            self.table.setCurrentCell(row, 0)
            self.table.scrollToBottom()

    def select_round(self, row, column):
        number = self.results[row]["number"]
        self.execution_log.select(number)
        # 다음 회차를 촬영하는 동안 이미 선택된 행을 다시 누르면 currentCellChanged가 오지 않는다.
        self.details(row)

    def details(self, row, *_):
        if row < 0 or row >= len(self.results):
            return
        data = self.results[row]
        if self.execution_log.selected_number not in (None, data["number"]):
            self.execution_log.select(data["number"])
        metrics = data["metrics"]
        # 편집 중인 입력값과 선택한 회차의 관측 결과를 혼동하지 않도록 구분한다.
        lines = []
        if "conveyor" in metrics:
            belt = metrics["conveyor"]
            lines.append(f"컨베이어 {belt['speed_mm_s']} mm/s · 지연 {belt['delay_ms']} ms"
                         f" · 보상 {belt['compensation_ms']} ms · 관절 명령 {metrics['command_count']}건")
            if "contact_error_mm" in belt:
                lines.append(f"속력 추정 {belt['measured_speed_mm_s']:.2f} mm/s"
                             f" · 파지 중심 오차 {belt['contact_error_mm']:.2f} mm")
        elif "command_count" in metrics:
            planning = metrics.get("planning", {})
            increase = planning.get("selected_increase_mm")
            route = f"상승 +{increase} mm" if increase is not None else "경로 미선택"
            crossing = planning.get("measured_clearance_mm")
            clearance = f" · 펜스 위 {crossing:.1f} mm" if crossing is not None else ""
            lines.append(f"{route} · 관절 명령 {metrics['command_count']}건{clearance}")
        if data.get("settings", {}).get("vision_guided"):
            vision = metrics.get("vision")
            self.show_observation(vision, data["number"])
            if vision and "planning" not in metrics:
                errors = f"인식 오차 {vision['position_error_mm']:.2f} mm · {vision['angle_error_deg']:.2f}°"
                if "control_angle_error_deg" in vision:
                    errors += (f"    제어 오차 {vision['control_position_error_mm']:.2f} mm"
                               f" · {vision['control_angle_error_deg']:.2f}°")
                lines.append(errors)
        if data["reason"]:
            lines.append(data["reason"])
        if data.get("recovery_reason"):
            lines.append(f"복구 중단 · {data['recovery_reason']}")
        if "gap_mm" in metrics:
            measured = f"실측 파지 폭 {metrics['gap_mm']:.2f} mm"
            if "transfer_peak_offset_mm" in metrics:
                measured += f" · 이송 중 최대 상대 오차 {metrics['transfer_peak_offset_mm']:.2f} mm"
            lines.append(measured)
        if "minimum_lift_mm" in metrics and "home_error_deg" in metrics:
            lines.append(f"이송 중 최소 상승 {metrics['minimum_lift_mm']:.1f} mm"
                         f" · 복귀 각도 오차 {metrics['home_error_deg']:.3f}°")
        self.note.setText("\n".join(lines))

    def refresh(self):
        connected = self.ready and time.monotonic() - self.last_seen < 2
        if self.pending and time.monotonic() - self.sent_at > 5:
            self.pending = None
            self.note.setText("실행 요청에 대한 응답이 없습니다.")
            self.conveyor.reject(self.note.text())
            if self.paths.requested:
                self.paths.outcome.setText(self.note.text())
                self.paths.requested = False
        if not connected:
            self.status.setText("시뮬레이터 연결 대기")
            self.position.setText("부품 위치 수신 대기")
        idle = not self.active and not self.pending
        self.manual.refresh(connected and idle)
        if self.manual.rejection:
            self.manual.status.setText(f"수동 명령 거절 · {self.manual.rejection}")
        elif self.active:
            self.manual.status.setText("자동 이송 중 · 수동 명령 잠금")
        for editor in self.editors:
            editor.setEnabled(idle)
        self.fixed_mode.setEnabled(idle)
        self.vision_mode.setEnabled(idle)
        self.angle_editor.setEnabled(idle and self.vision_mode.isChecked())
        available = connected and idle and self.publisher.get_subscription_count() > 0
        self.start.setEnabled(available)
        self.paths.update_controls(available)
        self.conveyor.update_controls(available)


class WorkcellWindow(QSplitter):
    """위에는 Gazebo와 조작부, 아래에는 높이를 조절할 수 있는 로그를 둔다."""
    def __init__(self, node, gazebo_window):
        super().__init__(Qt.Vertical)
        self.setWindowFlags(Qt.FramelessWindowHint)
        self.setGeometry(QApplication.primaryScreen().geometry())
        self.setStyleSheet(Path("config/manual.qss").read_text(encoding="utf-8"))
        self.setChildrenCollapsible(False)
        self.setHandleWidth(9)
        self.setOpaqueResize(False)
        self.workspace = QWidget()
        row = QHBoxLayout(self.workspace)
        row.setContentsMargins(0, 0, 0, 0)
        row.setSpacing(0)
        # Gazebo의 원래 3D 창을 포함해 경계선을 옮길 때 렌더링 영역도 함께 바뀐다.
        # 카메라가 측정한 점을 넓게 볼 수 있게 왼쪽 화면만 교체한다.
        self.views = QStackedWidget()
        self.views.addWidget(QWidget.createWindowContainer(gazebo_window))
        row.addWidget(self.views, 1)
        self.execution_log = ExecutionLog()
        self.panel = ControlPanel(node, self.execution_log)
        self.views.addWidget(self.panel.cloud.canvas)
        self.views.addWidget(self.panel.rotation.canvas)
        self.views.addWidget(self.panel.paths.canvas)
        self.panel.currentChanged.connect(self.select_view)
        self.panel.paths.view_changed.connect(lambda: self.select_view(self.panel.currentIndex()))
        row.addWidget(self.panel)
        self.addWidget(self.workspace)
        self.addWidget(self.execution_log)
        self.setSizes([610, 245])
        self.splitterMoved.connect(self.execution_log.scroll_to_latest)
        self.handle(1).setToolTip("위아래로 드래그하여 로그 높이 조절")
        self.execution_log.expand.toggled.connect(self.toggle_log)
        QShortcut(Qt.Key_Escape, self, activated=lambda: self.execution_log.expand.setChecked(False))

    def select_view(self, index):
        panel = self.panel.widget(index)
        if panel is self.panel.paths and panel.running:
            self.views.setCurrentIndex(0)
        elif panel in (self.panel.cloud, self.panel.rotation, self.panel.paths):
            self.views.setCurrentWidget(panel.canvas)
        else:
            self.views.setCurrentIndex(0)

    def toggle_log(self, expanded):
        self.workspace.setVisible(not expanded)
        self.execution_log.expand.setText("화면 복원" if expanded else "전체 화면")
        QTimer.singleShot(0, self.execution_log.scroll_to_latest)


if __name__ == "__main__":
    rclpy.init()
    application = QApplication([])
    node = rclpy.create_node("workcell_panel")
    window = WorkcellWindow(node, QWindow.fromWinId(int(os.environ["GAZEBO_WINDOW"])))
    # 로그가 전체 화면인 상태에서 종료해도 임시 검사 부품을 정리한다.
    application.aboutToQuit.connect(window.panel.rotation.leave)
    window.show()
    application.exec()
    node.destroy_node()
    rclpy.shutdown()
