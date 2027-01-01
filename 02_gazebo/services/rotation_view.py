"""위에서 관측한 동일한 점군을 두 방식으로 감싸고 회전 추정과 중심 좌표를 비교한다."""
from time import monotonic

from PyQt5.QtCore import QPointF, QRectF, Qt, QTimer
from PyQt5.QtGui import QColor, QFont, QPainter, QPen, QPolygonF
from PyQt5.QtWidgets import (QGridLayout, QHBoxLayout, QLabel, QPushButton, QSpinBox,
                             QVBoxLayout, QWidget)
from gz.transport13 import Node as GazeboNode

from automation.rotation import (ANGLE_LIMIT, DEFAULT_SIZES, SIZE_LIMITS, PartSize,
                                 assess_direction, measure_inspection_parts, resolution_angle,
                                 rotation_centers)
from services.number_input import with_step_buttons
from services.point_cloud import base_coordinates
from services.rotation_capture import (DEFAULT_CENTERS, RotationCapture, prepare_models,
                                       set_parts, timestamp)

PARTS = ("A", "B", "C")


class RotationCanvas(QWidget):
    """빈틈을 채우지 않고 측정한 점만 그린다. 두 행에 같은 배율과 같은 중심을 쓴다."""
    def __init__(self):
        super().__init__()
        self.results = []
        self.angles = ()
        self.message = "부품별 회전각과 크기를 설정한 뒤 ‘적용 및 측정’을 누르세요."

    def paintEvent(self, event):
        painter = QPainter(self)
        painter.setRenderHint(QPainter.Antialiasing)
        painter.fillRect(self.rect(), QColor("#091422"))
        painter.setFont(QFont("NanumGothic", 12))
        painter.setPen(QColor("#c5dcef"))
        if not self.results:
            painter.drawText(self.rect(), Qt.AlignCenter, self.message)
            return
        painter.drawText(20, 28, "윗면 비교    /    동일한 카메라 프레임")
        painter.setFont(QFont("NanumGothic", 10))
        painter.drawText(self.rect().adjusted(0, 13, -20, 0), Qt.AlignRight | Qt.AlignTop,
                         "+X 위쪽    ·    +Y 왼쪽    ·    십자선은 윗면 중심")
        column_width = (self.width()-40)/3
        row_height = (self.height()-85)/2
        # 세 카드의 크기가 달라도 점 사이 간격은 화면 전체에서 동일한 배율로 그린다.
        span = max(81, 1.12 * max(max(result.spans) for result in self.results))
        scale = max(0.1, min(column_width-36, row_height-72)/span)
        for index, (result, angle) in enumerate(zip(self.results, self.angles)):
            left = 20 + index*column_width
            painter.setPen(QColor("#e3effa"))
            painter.setFont(QFont("NanumGothic", 12, QFont.Bold))
            painter.drawText(QRectF(left, 40, column_width, 28), Qt.AlignCenter,
                             f"부품 {PARTS[index]}    {angle:.0f}°    ·    {len(result.points)}점")
            # 화면에서 +X는 위, +Y는 왼쪽이다. 줌이나 표시 위치가 측정값에 개입하지 않는다.
            center_x = left + column_width/2
            for row, (corners, title, color, dimensions) in enumerate((
                    (result.aligned_corners, "축 정렬 경계 상자", "#ffbf70",
                     f"X {result.spans[0]:.2f}    Y {result.spans[1]:.2f} mm"),
                    (result.oriented_corners, "회전 경계 상자", "#65e4d2",
                     f"길이 {result.length:.2f}    폭 {result.width:.2f} mm"))):
                top = 74 + row*row_height
                center_y = top + (row_height-8)/2
                card = QRectF(left+4, top, column_width-8, row_height-8)
                painter.setPen(QPen(QColor("#243952"), 1))
                painter.setBrush(QColor("#101f32"))
                painter.drawRoundedRect(card, 10, 10)
                painter.setPen(QColor(color))
                painter.setFont(QFont("NanumGothic", 11, QFont.Bold))
                painter.drawText(card.adjusted(0, 9, 0, 0), Qt.AlignHCenter | Qt.AlignTop, title)
                painter.setFont(QFont("NanumGothic", 11))
                painter.drawText(card.adjusted(0, 0, 0, -10), Qt.AlignHCenter | Qt.AlignBottom, dimensions)

                def project(position):
                    return QPointF(center_x - (position[1]-result.center[1])*scale,
                                   center_y - (position[0]-result.center[0])*scale)

                painter.setPen(QPen(QColor("#91abc9"), 2.3, Qt.SolidLine, Qt.RoundCap))
                painter.drawPoints(QPolygonF([project(point) for point in result.points]))
                painter.setBrush(Qt.NoBrush)
                painter.setPen(QPen(QColor(color), 2))
                painter.drawPolygon(QPolygonF([project(point) for point in corners]))
                painter.setPen(QPen(QColor("#ffffff"), 2))
                painter.drawLine(QPointF(center_x-7, center_y), QPointF(center_x+7, center_y))
                painter.drawLine(QPointF(center_x, center_y-7), QPointF(center_x, center_y+7))


class RotationPanel(QWidget):
    """회전 실습에서만 검사 부품 3개의 간격을 넓힌다. 이송 제어기에는 연결하지 않는다."""
    def __init__(self):
        super().__init__()
        self.canvas = RotationCanvas()
        self.node = None
        self.capture = None
        self.needs_restore = False
        self.timer = QTimer(self)
        self.timer.timeout.connect(self.refresh)
        layout = QVBoxLayout(self)
        layout.setContentsMargins(16, 8, 16, 9)
        layout.setSpacing(5)
        layout.addWidget(QLabel("검사 부품 설정    /    크기 단위 mm", objectName="model"))
        self.status = QLabel("회전 시 겹치지 않도록 부품 간격을 조정합니다.", objectName="status")
        layout.addWidget(self.status)
        self.inputs = QWidget()
        settings = QGridLayout(self.inputs)
        settings.setContentsMargins(0, 0, 0, 0)
        settings.setSpacing(4)
        self.editors = []
        self.size_inputs = []
        for column, title in enumerate(("부품", "회전각", "길이", "폭", "높이")):
            settings.addWidget(QLabel(title, objectName="caption"), 0, column, Qt.AlignCenter)
        for row, (angle, size) in enumerate(zip((0, 45, 90), DEFAULT_SIZES), 1):
            settings.addWidget(QLabel(PARTS[row-1]), row, 0, Qt.AlignCenter)
            fields = []
            for column, (value, bounds) in enumerate(zip((angle, *size), ((0, 360), *SIZE_LIMITS)), 1):
                editor = QSpinBox()
                editor.setRange(*bounds)
                if column == 1:
                    editor.setSuffix("°")
                editor.setValue(value)
                editor.setMinimumHeight(34)
                editor.setAlignment(Qt.AlignCenter)
                editor.valueChanged.connect(self.mark_edited)
                fields.append(editor)
                settings.addWidget(with_step_buttons(editor), row, column)
            self.editors.append(fields[0])
            self.size_inputs.append(fields[1:])
        layout.addWidget(self.inputs)
        layout.addWidget(QLabel("길이 30~100    폭 15~80    높이 10~50    ·    폭 ≤ 길이", objectName="caption"))
        actions = QHBoxLayout()
        self.apply = QPushButton("적용 및 측정", objectName="execute")
        self.apply.clicked.connect(self.measure)
        self.restore = QPushButton("기본값 복원", objectName="cameraMode")
        self.restore.clicked.connect(self.reset_layout)
        for button, stretch in ((self.apply, 3), (self.restore, 2)):
            button.setMinimumHeight(39)
            actions.addWidget(button, stretch)
        layout.addLayout(actions)
        layout.addWidget(QLabel(f"긴 변 방향 검증    ·    허용 오차 {ANGLE_LIMIT:g}° 이하", objectName="logTitle"))
        self.angle_cells = self.result_grid(layout, ("부품", "Gazebo", "추정각", "오차", "판정"))
        layout.addWidget(QLabel("윗면 중심    ·    로봇 베이스 기준 (mm)", objectName="logTitle"))
        self.position_cells = self.result_grid(layout, ("부품", "X", "Y", "Z"))
        note = QLabel("180° 차이는 같은 방향입니다. 긴 변 구분이 어렵거나 3° 초과 오차가 해상도 영향 범위에 들면 보류합니다. 판정에 마우스를 올려 기준을 확인하세요.", objectName="caption")
        note.setWordWrap(True)
        layout.addStretch()
        layout.addWidget(note)

    @staticmethod
    def result_grid(layout, titles):
        grid = QGridLayout()
        grid.setVerticalSpacing(4)
        for column, title in enumerate(titles):
            grid.addWidget(QLabel(title, objectName="caption"), 0, column, Qt.AlignCenter)
            grid.setColumnStretch(column, 2 if column else 1)
        cells = []
        for row, name in enumerate(PARTS, 1):
            grid.addWidget(QLabel(name), row, 0, Qt.AlignCenter)
            values = [QLabel("—", objectName="value") for _ in titles[1:]]
            for column, label in enumerate(values, 1):
                grid.addWidget(label, row, column, Qt.AlignCenter)
            cells.append(values)
        layout.addLayout(grid)
        return cells

    def mark_edited(self):
        if self.canvas.results:
            self.clear_result("변경한 조건으로 ‘적용 및 측정’을 누르세요.")
        self.status.setText("설정 변경됨    ·    적용 후 새 결과가 표시됩니다.")

    def clear_result(self, message):
        self.canvas.message = message
        self.canvas.results = []
        self.canvas.update()
        for row in self.angle_cells + self.position_cells:
            for label in row:
                label.setText("—")
                label.setToolTip("")

    def finish(self):
        self.timer.stop()
        if self.capture is not None:
            self.capture.close()
            self.capture = None
        for widget in (self.apply, self.inputs):
            widget.setEnabled(True)

    def measure(self):
        self.finish()
        angles = tuple(editor.value() for editor in self.editors)
        sizes = tuple(PartSize(*(field.value() for field in row)) for row in self.size_inputs)
        try:
            centers = rotation_centers(sizes)
        except ValueError as error:
            self.fail(str(error))
            return
        self.clear_result("Gazebo에서 적용 후의 카메라 프레임을 기다립니다.")
        self.status.setText("배치 확인 및 점군 수신 중")
        self.needs_restore = True
        if self.node is None:
            self.node = GazeboNode()
        try:
            names = prepare_models(self.node, centers, sizes)
            if not set_parts(self.node, centers, angles, sizes, names):
                raise RuntimeError("회전 요청 실패 · Gazebo 연결을 확인하세요.")
            self.capture = RotationCapture(self.node, centers, angles, sizes, names)
        except RuntimeError as error:
            self.restore_scene()
            self.fail(str(error) if not self.needs_restore else "배치 오류 · 기본값 복원을 재시도하세요.")
            return
        for widget in (self.apply, self.inputs):
            widget.setEnabled(False)
        self.deadline = monotonic() + 6
        self.timer.start(50)

    def fail(self, reason):
        self.finish()
        self.clear_result(reason)
        self.status.setText("판정 보류    ·    다시 측정하세요.")

    def refresh(self):
        if self.capture is None:
            return
        sample = self.capture.sample()
        if sample is None:
            if monotonic() >= self.deadline:
                self.fail("설정한 자세와 같은 시점의 카메라 데이터를 확인하지 못했습니다.")
            return
        image, actual = sample
        centers, sizes = self.capture.centers, self.capture.sizes
        self.finish()
        try:
            positions, _, _ = base_coordinates(image)
            results = measure_inspection_parts(positions, centers, sizes)
        except ValueError as error:
            self.fail(str(error))
            return
        self.canvas.results, self.canvas.angles = results, actual
        self.canvas.update()
        spacing = centers[0][1] - centers[1][1]
        self.status.setText(f"측정 완료    ·    간격 {spacing} mm    ·    {timestamp(image):.2f}초")
        for index, (result, reference) in enumerate(zip(results, actual)):
            fields = self.angle_cells[index]
            fields[0].setText(f"{reference:.0f}°")
            for label, value in zip(self.position_cells[index], result.center):
                label.setText(f"{value:.2f}")
            error, verdict = assess_direction(result, reference)
            if error is None:
                explanation = "정사각형 또는 측정한 두 변의 길이 차이가 2.5 mm 미만입니다."
            else:
                fields[1].setText(f"{result.yaw:.2f}°")
                fields[2].setText(f"{error:.2f}°")
                limit = resolution_angle(result)
                explanation = f"합격 기준 {ANGLE_LIMIT:g}° 이하"
                if limit > ANGLE_LIMIT:
                    explanation += f" · {ANGLE_LIMIT:g}° 초과 ~ {limit:.2f}° 이하는 해상도 영향으로 보류"
            fields[3].setToolTip(explanation)
            fields[3].setText(verdict)
            color = {"보류": "#ffbf70", "PASS": "#66ebd3", "FAIL": "#ff8e88"}[verdict]
            fields[3].setStyleSheet(f"color: {color}")

    def restore_scene(self):
        """먼저 기본 시편을 상판으로 돌려보내고 임시 모델만 정리한다."""
        if self.node is None:
            self.node = GazeboNode()
        try:
            restored = set_parts(self.node, DEFAULT_CENTERS, (0, 0, 0))
            prepare_models(self.node, DEFAULT_CENTERS, DEFAULT_SIZES)
            self.needs_restore = not restored
        except RuntimeError:
            self.needs_restore = True

    def reset_layout(self):
        self.finish()
        self.restore_scene()
        for angle, fields, size in zip(self.editors, self.size_inputs, DEFAULT_SIZES):
            angle.setValue(0)
            for field, value in zip(fields, size):
                field.setValue(value)
        self.clear_result("부품별 회전각과 크기를 설정한 뒤 ‘적용 및 측정’을 누르세요.")
        self.status.setText("기본 배치 복원 실패 · 다시 시도하세요." if self.needs_restore
                            else "기본 배치    ·    부품 3개 모두 0°")

    def leave(self):
        if self.needs_restore:
            self.finish()
            self.restore_scene()
            self.clear_result("‘적용 및 측정’을 누르면 입력한 크기와 회전각을 적용합니다.")
            self.status.setText("기본 배치 복원 실패 · 다시 시도하세요." if self.needs_restore
                                else "기본 배치로 돌아왔습니다. 설정은 다시 적용할 수 있습니다.")
        self.node = None

    def hideEvent(self, event):
        # 로그 전체 화면은 부모 작업 영역만 숨긴다. 탭 자체가 숨겨질 때만 시편을 복원한다.
        if self.isHidden() or not self.window().isVisible():
            self.leave()
        super().hideEvent(event)
