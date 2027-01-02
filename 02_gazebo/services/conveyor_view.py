"""컨베이어 실습. 화면에서는 조건만 보내고 속력과 오차는 실행기의 측정값으로 채운다."""
from PyQt5.QtCore import Qt
from PyQt5.QtWidgets import QGridLayout, QHBoxLayout, QLabel, QPushButton, QSpinBox, QVBoxLayout, QWidget

from automation.plan import CONVEYOR_SPEED_LIMITS, GRIP_TIMING_LIMITS, INPUT_RANGES
from services.number_input import with_step_buttons


def timing_text(milliseconds):
    """설정 화면과 결과 화면에서 부호를 일찍/늦게로 풀어 쓴다. 판정은 원본 값으로 한다."""
    if abs(milliseconds) < 0.5:
        return "시차 0 ms"
    direction = "일찍" if milliseconds < 0 else "늦게"
    return f"{abs(milliseconds):.0f} ms {direction}"


class ConveyorPanel(QWidget):
    def __init__(self):
        super().__init__()
        self.requested = False
        self.round = None
        self.editors = []
        self.fields = {}
        self.presets = {}
        self.values = {}
        layout = QVBoxLayout(self)
        layout.setContentsMargins(20, 14, 20, 12)
        layout.setSpacing(6)
        layout.addWidget(QLabel("UR5e    /    CONVEYOR", objectName="model"))
        layout.addWidget(QLabel("이동 부품 파지", objectName="title"))
        self.route = QLabel(objectName="caption")
        layout.addWidget(self.route)
        self.show_route(515, 150)
        # 실습 조건을 불러와도 사용자가 시작 버튼을 누르기 전에는 로봇에 명령을 보내지 않는다.
        choices = QHBoxLayout()
        for number, label, delay, compensation in (
                (5, "보상 없음", 500, 0), (6, "일치", 500, 500),
                (7, "보상 부족", 500, 200), (8, "과보상", 200, 500)):
            button = QPushButton(f"TC-{number:03}  {label}", objectName="logAction")
            button.setToolTip(f"15 mm/s · 지연 {delay} ms · 보상 {compensation} ms · 1회")
            button.clicked.connect(lambda _, delay=delay, compensation=compensation:
                                   self.load_preset(delay, compensation))
            self.presets[number] = button
            choices.addWidget(button)
        layout.addLayout(choices)
        controls = QGridLayout()
        for column, (key, label, limits, default, step) in enumerate((
                ("conveyor_speed", "벨트 속력 (mm/s)", CONVEYOR_SPEED_LIMITS, 15, 5),
                ("grip_delay_ms", "파지 지연 (ms)", GRIP_TIMING_LIMITS, 0, 100),
                ("grip_compensation_ms", "지연 보상 (ms)", GRIP_TIMING_LIMITS, 0, 100),
                ("repeats", "테스트 반복 횟수", INPUT_RANGES["repeats"], 1, 1))):
            field = QSpinBox()
            field.setRange(*limits)
            field.setValue(default)
            field.setAlignment(Qt.AlignCenter)
            field.setMinimumHeight(34)
            field.setSingleStep(step)
            editor = with_step_buttons(field)
            self.fields[key] = field
            self.editors.append(editor)
            controls.addWidget(QLabel(label), 0, column)
            controls.addWidget(editor, 1, column)
        layout.addSpacing(4)
        layout.addLayout(controls)
        self.preview = QLabel(objectName="caption")
        for field in self.fields.values():
            field.valueChanged.connect(self.preview_timing)
        self.preview_timing()
        layout.addWidget(self.preview)
        self.execute = QPushButton("이동 부품 이송 시작", objectName="execute")
        self.execute.setMinimumHeight(39)
        layout.addWidget(self.execute)
        self.status = QLabel("실행 대기   ·   부품이 청록색 파지선에 도착할 때 잡습니다.", objectName="status")
        self.status.setWordWrap(True)
        layout.addWidget(self.status)
        layout.addWidget(QLabel("깊이 카메라 관측 및 도착 예측", objectName="model"))
        self.tracking = QLabel("카메라 관측 대기", objectName="observation")
        self.tracking.setMinimumHeight(53)
        self.tracking.setWordWrap(True)
        layout.addWidget(self.tracking)
        layout.addWidget(QLabel("도착 0.80초 전을 기준으로 보상만큼 먼저 요청하고 지연만큼 기다립니다.", objectName="caption"))
        layout.addSpacing(4)
        layout.addWidget(QLabel("파지 및 배치 결과", objectName="model"))
        measured = QGridLayout()
        for index, (label, key) in enumerate((
                ("닫히는 동안 이동", "movement_during_close_mm"), ("접촉 추정 시점 X", "contact_x_mm"),
                ("파지 중심 오차", "contact_error_mm"), ("최종 배치 오차", "error_mm"))):
            value = QLabel("—", objectName="value")
            self.values[key] = value
            row, column = divmod(index, 2)
            measured.addWidget(QLabel(label), row, column*2)
            measured.addWidget(value, row, column*2+1, Qt.AlignRight)
        measured.setHorizontalSpacing(16)
        measured.setVerticalSpacing(10)
        layout.addLayout(measured)
        self.contact_time = QLabel(objectName="caption")
        layout.addWidget(self.contact_time)
        layout.addWidget(QLabel("파지 중심 오차 ≤ 3 mm    ·    최종 배치 오차 ≤ 5 mm", objectName="caption"))
        layout.addWidget(QLabel("손가락 간격이 40.3 mm 이하가 된 순간을 접촉 시점으로 봅니다.", objectName="caption"))
        self.outcome = QLabel("회차별 결과는 자동 이송 검증 탭에서도 확인할 수 있습니다.", objectName="observation")
        self.outcome.setWordWrap(True)
        layout.addWidget(self.outcome)
        layout.addStretch()
        self.update_controls(False)

    def show_route(self, pick_x, pick_y):
        self.route.setText(f"부품 출발 X 680 mm    →    파지선 X {pick_x} mm    ·    Y {pick_y} mm")

    def load_preset(self, delay, compensation):
        self.fields["conveyor_speed"].setValue(15)
        self.fields["grip_delay_ms"].setValue(delay)
        self.fields["grip_compensation_ms"].setValue(compensation)
        self.fields["repeats"].setValue(1)
        self.show_route(515, 150)

    def preview_timing(self):
        # 현재 입력한 두 시간만으로 계산한 이론값이다. 아래의 실측 결과에는 영향을 주지 않는다.
        offset = self.fields["grip_delay_ms"].value() - self.fields["grip_compensation_ms"].value()
        distance = self.fields["conveyor_speed"].value() * abs(offset) / 1000
        side = "전" if offset < 0 else "통과"
        position = f"파지선 {distance:.2f} mm {side}" if offset else "파지선과 일치"
        self.preview.setText(f"설정상 예상 접촉    ·    {timing_text(offset)}    ·    {position}")

    def settings(self):
        self.requested = True
        self.show_route(515, 150)
        return dict(pick_x=515, pick_y=150, **{key: field.value() for key, field in self.fields.items()})

    def update_controls(self, available):
        self.execute.setEnabled(available)
        for editor in self.editors:
            editor.setEnabled(available)
        for button in self.presets.values():
            button.setEnabled(available)

    def reject(self, reason):
        if self.requested:
            self.status.setText(reason)
            self.requested = False

    def observe_execution(self, data):
        """같은 회차의 진행 상태만 갱신한다. 다음 회차가 시작되면 이전 측정값을 지운다."""
        settings = data.get("settings", {})
        if not settings.get("conveyor_speed") or not data.get("active"):
            return
        self.requested = False
        current = (data["token"], data["number"])
        if self.round != current:
            self.round = current
            self.show_route(settings["pick_x"], settings["pick_y"])
            for key, field in self.fields.items():
                field.setValue(settings[key])
            self.tracking.setText("카메라 관측 대기")
            self.contact_time.clear()
            self.outcome.setText("부품을 들어 올린 뒤 이송과 배치, 원점 복귀까지 확인합니다.")
            for value in self.values.values():
                value.setText("—")

        metrics = data.get("metrics", {})
        details = data.get("conveyor", metrics.get("conveyor", {}))
        if "measured_speed_mm_s" in details:
            # 절대 시뮬레이션 시각 대신 마지막 사진을 기점으로 한 남은 시간을 보여 준다.
            remaining = details["arrival_seconds"] - details["last_seconds"]
            closing = details["close_seconds"] - details["last_seconds"]
            self.tracking.setText(
                f"{details['sample_count']}장   ·   X {details['first_x_mm']:.1f} → {details['last_x_mm']:.1f} mm"
                f"   ·   추정 속력 {details['measured_speed_mm_s']:.2f} mm/s\n"
                f"마지막 촬영 후   닫힘 명령 예정 {closing:.2f}초   ·   파지선 도착 예상 {remaining:.2f}초")
        for key, value in self.values.items():
            measured = metrics.get(key, details.get(key))
            if measured is not None:
                value.setText(f"{measured:.2f} mm")
        if "timing_error_ms" in details:
            self.contact_time.setText(f"접촉 추정 시점    ·    예상 도착 대비 {timing_text(details['timing_error_ms'])}")
        progress = f"{data['number']} / {data['total']}회"
        if data["event"] == "result":
            self.status.setStyleSheet("" if data["result"] == "PASS" else "background: #402b2c; color: #ffbe99;")
            self.status.setText(f"{progress}  ·  {data['result']}  ·  {settings['conveyor_speed']} mm/s"
                                f"  ·  지연 {settings['grip_delay_ms']} ms  ·  보상 {settings['grip_compensation_ms']} ms")
            reasons = [data.get("reason"), data.get("recovery_reason")]
            self.outcome.setText("  ·  ".join(filter(None, reasons)) or "이동 부품 파지, 이송 및 원점 복귀 완료")
        else:
            if self.status.styleSheet():
                self.status.setStyleSheet("")
            position = f"    ·    부품 X {data['part'][0]:.1f} mm" if "part" in data else ""
            self.status.setText(f"{progress}    ·    {data['stage']}{position}")
