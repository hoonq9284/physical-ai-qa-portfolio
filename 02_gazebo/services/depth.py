"""깊이 영상의 부품 중심 자동 검증과 두 표면의 높이 수동 측정."""
import time

import numpy as np
from PyQt5.QtCore import QPointF, QRectF, Qt, QTimer
from PyQt5.QtGui import QColor, QImage, QPainter, QPen, QPixmap
from PyQt5.QtWidgets import (
    QButtonGroup, QGridLayout, QHBoxLayout, QLabel, QPushButton, QStackedWidget, QVBoxLayout, QWidget,
)
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image

from automation.depth_verification import (
    POSITION_LIMIT, MeasurementUnavailable, assess_position, measure_surface,
)
from services.depth_reference import ReferenceStream


def read_depth(message):
    """32비트 실수로 받은 깊이(m)를 mm로 변환한다. 각 행의 여백은 픽셀에서 제외한다."""
    if (message.encoding != "32FC1" or message.width <= 0 or message.height <= 0
            or message.step < message.width * 4 or len(message.data) != message.height * message.step):
        raise ValueError("깊이 영상 형식을 확인하세요")
    pixels = np.ndarray((message.height, message.width), buffer=message.data,
                        dtype=">f4" if message.is_bigendian else "<f4", strides=(message.step, 4))
    depths = pixels.astype(np.float64) * 1000
    depths[~np.isfinite(depths) | (depths <= 0)] = np.nan
    return depths


def depth_image(depths):
    """깊이를 색으로 표현한다. 선택한 지점의 수치는 색상 변환 전 데이터에서 읽는다."""
    valid = np.isfinite(depths)
    # 센서 가까이 있는 팔은 주황, 작업대에 가까운 표면은 청록과 파랑으로 구분한다.
    distances = (100, 700, 825, 860, 900, 1200)
    colors = ((255, 147, 71), (255, 203, 113), (85, 241, 180),
              (39, 186, 191), (38, 79, 135), (17, 37, 69))
    image = np.zeros((*depths.shape, 3), dtype=np.uint8)
    for channel, intensities in enumerate(zip(*colors)):
        image[:, :, channel][valid] = np.interp(depths[valid], distances, intensities)
    height, width = depths.shape
    return QImage(image.data, width, height, width * 3, QImage.Format_RGB888).copy()


class DepthPanel(QWidget):
    def __init__(self, node):
        super().__init__()
        self.node = node
        self.subscription = None
        self.depths = None
        self.points = []
        self.last_received = 0
        self.reference = None
        self.measurement = None
        self.pending = None
        # 기준 표본이 영상보다 조금 늦게 도착할 수 있다. 화면 스레드를 멈추지 않고 기다린다.
        self.delay = QTimer(self)
        self.delay.setSingleShot(True)
        self.delay.timeout.connect(self.verify)
        layout = QVBoxLayout(self)
        layout.setContentsMargins(20, 8, 20, 10)
        layout.setSpacing(6)
        mode_row = QHBoxLayout()
        self.modes = QButtonGroup(self)
        self.automatic = QPushButton("부품 중심 자동 검증")
        self.manual = QPushButton("두 지점 수동 측정")
        for button in (self.automatic, self.manual):
            button.setObjectName("cameraMode")
            button.setCheckable(True)
            self.modes.addButton(button)
            mode_row.addWidget(button)
        self.automatic.setChecked(True)
        layout.addLayout(mode_row)
        self.status = QLabel("카메라 연결 대기", objectName="status")
        layout.addWidget(self.status)
        self.map_view = QLabel("깊이 영상 수신 대기")
        self.map_view.setFixedSize(400, 300)
        self.map_view.setAlignment(Qt.AlignCenter)
        self.map_view.setCursor(Qt.CrossCursor)
        self.map_view.mousePressEvent = self.pick
        layout.addWidget(self.map_view, 0, Qt.AlignHCenter)
        self.details = QStackedWidget()
        layout.addWidget(self.details)
        auto_page = QWidget()
        grid = QGridLayout(auto_page)
        grid.setContentsMargins(0, 0, 0, 0)
        grid.setSpacing(4)
        self.center = QLabel(objectName="model")
        grid.addWidget(self.center, 0, 0, 1, 4)
        self.values = []
        for row, name in enumerate(("윗면 중심 (mm)", "카메라", "로봇 베이스", "Gazebo 기준")):
            grid.addWidget(QLabel(name, objectName="caption"), row+1, 0)
            for column, axis in enumerate("XYZ", 1):
                label = QLabel(axis, objectName="caption" if row == 0 else "value")
                label.setAlignment(Qt.AlignRight | Qt.AlignVCenter)
                grid.addWidget(label, row+1, column)
                if row:
                    self.values.append(label)
        self.details.addWidget(auto_page)
        manual_page = QWidget()
        self.details.addWidget(manual_page)
        layout = QVBoxLayout(manual_page)
        layout.setContentsMargins(0, 0, 0, 0)
        layout.setSpacing(5)
        layout.addWidget(QLabel("① 파란 작업대와 ② 청록색 부품 윗면을 차례로 클릭하세요."))
        self.readings = [QLabel(), QLabel()]
        for reading in self.readings:
            layout.addWidget(reading)
        self.difference = QLabel(objectName="model")
        layout.addWidget(self.difference)
        layout.addStretch()
        self.reset = QPushButton("다시 측정", objectName="execute")
        self.reset.setFixedHeight(34)
        self.reset.clicked.connect(self.clear_selection)
        layout.addWidget(self.reset)
        self.watchdog = QTimer(self)
        self.watchdog.timeout.connect(self.check_stream)
        self.automatic.toggled.connect(self.switch_mode)
        self.switch_mode(True)

    def switch_mode(self, automatic):
        self.details.setCurrentIndex(0 if automatic else 1)
        self.map_view.setCursor(Qt.ArrowCursor if automatic else Qt.CrossCursor)
        self.clear_selection()
        self.track_reference(automatic and self.isVisible())

    def track_reference(self, enabled):
        if enabled and self.reference is None:
            self.reference = ReferenceStream()
        elif not enabled and self.reference is not None:
            self.reference.close()
            self.reference = None

    def showEvent(self, event):
        # 카메라 탭을 볼 때만 영상을 구독한다. 로봇의 명령과 판정에 관여하지 않는다.
        super().showEvent(event)
        if self.subscription is None:
            self.subscription = self.node.create_subscription(
                Image, "/workcell/depth", self.receive, qos_profile_sensor_data)
        self.track_reference(self.automatic.isChecked())
        self.watchdog.start(500)

    def hideEvent(self, event):
        self.watchdog.stop()
        self.track_reference(False)
        if self.subscription is not None:
            self.node.destroy_subscription(self.subscription)
            self.subscription = None
        self.clear_selection()
        super().hideEvent(event)

    def clear_results(self):
        self.measurement = None
        self.status.setStyleSheet("")
        self.center.setText("윗면 중심    —")
        for label in self.values:
            label.setText("—")

    def clear_selection(self):
        self.delay.stop()
        self.pending = None
        self.clear_results()
        self.points.clear()
        self.depths = None
        self.map_view.setText("깊이 영상 수신 대기")
        self.status.setText("카메라 연결 대기")
        self.readings[0].setText("① 작업대 깊이    —")
        self.readings[1].setText("② 부품 깊이        —")
        self.difference.setText("높이 차이    —")
        self.reset.setEnabled(False)

    def check_stream(self):
        if not self.points and self.depths is not None and time.monotonic() - self.last_received > 2:
            self.clear_selection()
            self.status.setText("깊이 영상 수신 중단")

    def receive(self, message):
        # 첫 클릭 시 한 프레임을 고정한다. 서로 다른 시점의 표면을 비교하지 않는다.
        if self.points:
            return
        try:
            depths = read_depth(message)
        except ValueError as error:
            self.clear_selection()
            self.status.setText(str(error))
            return
        self.last_received = time.monotonic()
        if self.automatic.isChecked():
            stamp = message.header.stamp
            self.pending = (depths, stamp.sec + stamp.nanosec / 1e9)
            if not self.delay.isActive():
                self.delay.start(85)
            return
        self.depths = depths
        self.status.setText("실시간    /    첫 지점을 클릭하면 영상이 고정됩니다")
        self.render_frame()

    def verify(self):
        if self.pending is None or self.reference is None:
            return
        self.depths, seconds = self.pending
        self.pending = None
        self.clear_results()
        try:
            if not self.reference.intrinsics:
                raise MeasurementUnavailable("카메라 설정 수신 대기")
            self.measurement = measure_surface(self.depths, self.reference.intrinsics)
            column, row = self.measurement.center
            self.center.setText(f"중심   {column:.1f} 열   /   {row:.1f} 행      ·      320 × 240")
            self.display_coordinates(0, self.measurement.camera)
            self.display_coordinates(1, self.measurement.base)
            # 정답 좌표는 영상으로 위치 추정을 마친 후에만 사용한다.
            reference = self.reference.at(seconds)
            self.display_coordinates(2, reference)
            error, verdict = assess_position(self.measurement.base, reference)
            self.status.setText(f"{verdict}     위치 오차  {error:.3f} mm     /     기준  {POSITION_LIMIT:g} mm 이하")
            if verdict == "FAIL":
                self.status.setStyleSheet("#status { color: #ffbcb4; background: #542637; }")
        except MeasurementUnavailable as error:
            self.status.setText(f"판정 보류    ·    {error}")
            self.status.setStyleSheet("#status { color: #ffd482; background: #423526; }")
        self.render_frame()

    def display_coordinates(self, row, coordinates):
        for label, value in zip(self.values[row*3:row*3+3], coordinates):
            label.setText(f"{value:.2f}")

    def render_frame(self):
        picture = QPixmap.fromImage(depth_image(self.depths)).scaled(self.map_view.size())
        painter = QPainter(picture)
        painter.setRenderHint(QPainter.Antialiasing)
        if self.measurement:
            # 원본 픽셀의 바깥 경계와 중심을 화면 크기에 맞춘다.
            left, top, right, bottom = self.measurement.bounds
            scale = picture.width() / self.depths.shape[1]
            bounds = QRectF(left*scale, top*scale, (right-left+1)*scale, (bottom-top+1)*scale)
            center = bounds.center()
            for color, width in (("#0a1d2c", 3), ("#ffec87", 1.5)):
                painter.setPen(QPen(QColor(color), width))
                painter.drawRect(bounds)
                for offset in (QPointF(5, 0), QPointF(0, 5)):
                    painter.drawLine(center-offset, center+offset)
        for index, (point, _) in enumerate(self.points, 1):
            painter.setPen(QPen(QColor("white"), 2))
            painter.setBrush(QColor("#101b2c"))
            painter.drawEllipse(point, 10, 10)
            painter.drawText(point.x()-10, point.y()-10, 20, 20, Qt.AlignCenter, str(index))
        painter.end()
        self.map_view.setPixmap(picture)

    def pick(self, event):
        if (self.automatic.isChecked() or event.button() != Qt.LeftButton
                or self.depths is None or len(self.points) == 2):
            return
        point = event.pos()
        if not self.map_view.rect().contains(point):
            return
        # 사용자가 보는 확대 영상에서 원본 영상의 열과 행으로 환산한다.
        height, width = self.depths.shape
        column = point.x() * width // self.map_view.width()
        row = point.y() * height // self.map_view.height()
        depth = self.depths[row, column]
        if not np.isfinite(depth):
            self.status.setText("측정할 수 없는 픽셀입니다. 다른 지점을 선택하세요.")
            return
        index = len(self.points)
        self.points.append((point, depth))
        self.reset.setEnabled(True)
        label = ("① 작업대", "② 부품")[index]
        self.readings[index].setText(f"{label} 깊이    {depth:.1f} mm     (열 {column}, 행 {row})")
        self.status.setText("영상 고정    /    두 번째 지점을 선택하세요")
        if len(self.points) == 2:
            # 카메라가 작업대에 수직이므로 카메라 축 방향 깊이의 차이가 높이다.
            difference = self.points[0][1] - depth
            self.difference.setText(f"높이 차이    {difference:.1f} mm")
            self.status.setText("측정 완료    /    다시 측정하면 실시간으로 돌아갑니다")
        self.render_frame()
