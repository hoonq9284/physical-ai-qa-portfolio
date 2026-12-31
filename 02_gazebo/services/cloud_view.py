"""점군을 마우스로 돌려 보는 Qt 화면. 작업대와 부품의 좌표는 변경하지 않는다."""
from functools import partial
from math import cos, radians, sin
from threading import Lock
import time

import numpy as np
from PyQt5.QtCore import Qt, QPointF, QRectF, QTimer
from PyQt5.QtGui import QColor, QFont, QImage, QPainter, QPen
from PyQt5.QtWidgets import (
    QButtonGroup, QGridLayout, QHBoxLayout, QLabel, QPushButton, QVBoxLayout, QWidget,
)
from gz.msgs10.camera_info_pb2 import CameraInfo
from gz.msgs10.pointcloud_packed_pb2 import PointCloudPacked
from gz.transport13 import Node as GazeboNode

from services.cloud_filters import height_mask, radius_mask, voxel_grid
from services.clustering import euclidean_clusters
from services.depth_reference import CAMERA_TOPIC
from services.point_cloud import ARM, INSPECTION, OTHER, SIDE, TABLE, TOP, classify

POINT_TOPIC = "/workcell/depth/points"
COLORS = {TABLE: "#518ed1", ARM: "#54e5c6", TOP: "#ffbd54", SIDE: "#f47748", OTHER: "#8799b3",
          INSPECTION: "#c7acff"}
GROUP_COLORS = ("#63eada", "#ffbd54", "#ff8db1", "#70b6ff", "#cdf78a", "#cbacff")
PALETTE = np.array([QColor(COLORS[i]).rgb() for i in range(len(COLORS))], dtype=np.uint32)
REGION_NAMES = ("작업대", "로봇 팔 추정", "이송 부품 윗면", "이송 부품 옆면 추정", "기타", "검사 구역 윗면")
CLUSTER_MODE = "객체 분리"
MODES = ("전체", "부품만", "윗면만", CLUSTER_MODE)
# 같은 프레임과 영역에 한 번에 하나씩 적용한다. 높이와 반경의 단위는 mm다.
FILTERS = ("실시간", "높이 범위", "복셀 격자", "고립점 제거")
CLUSTER_FILTER = len(FILTERS)
PRESETS = (
    (),
    (("58 ~ 62 mm", (58, 62)), ("2 ~ 62 mm", (2, 62)), ("−2 ~ 2 mm", (-2, 2))),
    (("5 mm", 5), ("10 mm", 10), ("20 mm", 20)),
    (("3 mm", 3), ("4 mm", 4), ("6 mm", 6)),
    (("5 mm", 5), ("20 mm", 20), ("40 mm", 40)),
)


def view_axes(yaw, elevation):
    """베이스 좌표를 화면 가로, 화면 아래, 관찰자 쪽 세 방향으로 투영한다."""
    angle, tilt = radians(yaw), radians(elevation)
    return np.array([[sin(angle), -cos(angle), 0],
                     [-cos(angle)*sin(tilt), -sin(angle)*sin(tilt), -cos(tilt)],
                     [-cos(angle)*cos(tilt), -sin(angle)*cos(tilt), sin(tilt)]],
                    dtype=np.float32)


def rasterize(projected, colors, width, height, size):
    """같은 화면 위치에서는 가까운 점을 앞에 표시한다. 점 사이에 표면을 만들지 않는다."""
    x, y = np.rint(projected[:, :2]).astype(np.int32).T
    visible = (x >= 0) & (x < width) & (y >= 0) & (y < height)
    indices = np.flatnonzero(visible)
    order = indices[np.argsort(projected[indices, 2])]
    # 픽셀에 깊이 순위를 기록하고, 확대 시에는 각 점의 화면상 크기만 키운다.
    pixels = np.zeros((height + size, width + size), dtype=np.int32)
    np.maximum.at(pixels, (y[order], x[order]), np.arange(1, len(order)+1, dtype=np.int32))
    for _ in range(size-1):
        np.maximum(pixels[:, 1:], pixels[:, :-1], out=pixels[:, 1:])
        np.maximum(pixels[1:], pixels[:-1], out=pixels[1:])
    palette = np.empty(len(order)+1, dtype=np.uint32)
    palette[0] = 0xff091422
    palette[1:] = colors[order]
    start = size // 2
    buffer = palette[pixels[start:start+height, start:start+width]]
    return QImage(buffer.data, width, height, width*4, QImage.Format_RGB32).copy()


class CloudCanvas(QWidget):
    """직교 투영으로 실제 3차원 점을 표시하며, 왼쪽 마우스는 회전, 오른쪽은 이동이다."""
    def __init__(self):
        super().__init__()
        self.setCursor(Qt.OpenHandCursor)
        self.mode = MODES[0]
        self.frame = None
        self.drag = None
        self.reset_view()

    def reset_view(self):
        self.yaw, self.elevation, self.zoom = 140, 32, 1.0
        self.pan = QPointF()
        self.origin = None
        self.update()

    def set_frame(self, frame, filter_index=0, setting=None):
        self.frame = frame
        self.groups = []
        if frame is None:
            self.points = self.colors = self.original_points = None
        else:
            selection = frame.selection(self.mode)
            points = self.original_points = frame.positions[selection]
            regions = frame.regions[selection]
            if filter_index == 1:
                keep = height_mask(points, *setting)
                points, regions = points[keep], regions[keep]
            elif filter_index == 2:
                points, regions = voxel_grid(points, regions, setting)
            elif filter_index == 3:
                keep = radius_mask(points, setting, minimum_neighbors=3)
                points, regions = points[keep], regions[keep]
            self.points = points
            self.colors = PALETTE[regions]
            if filter_index == CLUSTER_FILTER:
                # 측정점의 위치는 유지하고 연결된 점마다 같은 색을 칠한다.
                self.groups = euclidean_clusters(points, setting)
                for index, group in enumerate(self.groups):
                    self.colors[group] = QColor(GROUP_COLORS[index % len(GROUP_COLORS)]).rgb()
        self.update()

    def mousePressEvent(self, event):
        if event.button() in (Qt.LeftButton, Qt.RightButton):
            self.drag = event.pos()
            self.setCursor(Qt.ClosedHandCursor)

    def mouseReleaseEvent(self, event):
        self.drag = None
        self.setCursor(Qt.OpenHandCursor)

    def mouseMoveEvent(self, event):
        if self.drag is None:
            return
        delta = event.pos() - self.drag
        self.drag = event.pos()
        if event.buttons() & Qt.RightButton:
            self.pan += QPointF(delta)
        else:
            self.yaw = (self.yaw + delta.x()*0.5) % 360
            self.elevation = max(-90, min(90, self.elevation + delta.y()*0.5))
        self.update()

    def wheelEvent(self, event):
        self.zoom = max(0.3, min(8.0, self.zoom * 1.15 ** (event.angleDelta().y()/120)))
        self.update()

    def paintEvent(self, event):
        painter = QPainter(self)
        painter.fillRect(self.rect(), QColor("#091422"))
        painter.setRenderHint(QPainter.Antialiasing)
        painter.setFont(QFont("NanumGothic", 11))
        painter.setPen(QColor("#b1c9df"))
        if self.frame is None or not len(self.points):
            message = "포인트 클라우드 수신 대기" if self.frame is None else "표시할 점이 없습니다"
            painter.drawText(self.rect(), Qt.AlignCenter, message)
            return
        # 전체 보기에서는 최초의 중심을 유지해 팔이 움직여도 작업대가 흔들리지 않는다.
        # 부품 확대 모드는 화면을 벗어나지 않도록 현재 부품을 따라간다.
        if self.origin is None or self.mode != MODES[0]:
            self.origin = (self.original_points.min(axis=0) + self.original_points.max(axis=0)) / 2
        axes = view_axes(self.yaw, self.elevation)
        # 모드마다 기준 배율을 고정해 회전할 때 물체 크기가 달라지지 않게 한다.
        overview = self.mode == MODES[0]
        span = 1100 if overview else (148 if self.mode == CLUSTER_MODE else 109)
        scale = min(self.width(), self.height()) * self.zoom / span
        projected = (self.points - self.origin) @ axes.T
        # 전후 비교 시 일부 점이 사라져도 동일한 원본을 기준으로 화면을 맞춘다.
        if not overview:
            reference = (self.original_points - self.origin) @ axes.T
            projected -= (reference.min(axis=0) + reference.max(axis=0)) / 2
        for index, (dimension, offset) in enumerate(((self.width(), self.pan.x()), (self.height(), self.pan.y()))):
            coordinates = projected[:, index]
            coordinates *= scale
            coordinates += dimension/2 + offset
        size = 1 if overview and self.zoom <= 1.25 else (2 if overview else 5)
        picture = rasterize(projected, self.colors, self.width(), self.height(), size)
        painter.drawImage(0, 0, picture)

        # 색상만으로 구분하기 어려워도 표와 대조할 수 있게 각 점 묶음 위에 번호를 표시한다.
        for index, group in enumerate(self.groups[:len(GROUP_COLORS)]):
            screen = projected[group, :2]
            label = QRectF(float(screen[:, 0].mean())-24, float(screen[:, 1].min())-42, 48, 30)
            painter.setPen(QColor(GROUP_COLORS[index]))
            painter.drawText(label, Qt.AlignCenter, f"#{index+1}")

        # 기준축과 눈금은 보기에만 사용한다. 측정점 수에는 포함하지 않는다.
        painter.setPen(QColor("#d9edff"))
        painter.drawText(24, 33, f"로봇 베이스 기준    /    {self.mode}")
        painter.setFont(QFont("DejaVu Sans Mono", 10))
        painter.drawText(self.rect().adjusted(0, 16, -24, 0), Qt.AlignRight | Qt.AlignTop,
                         f"{self.yaw:03.0f}°   /   {self.elevation:+.0f}°     {self.zoom:.2f}×")
        length = next((n for n in (500, 200, 100, 50, 20, 10, 5, 2, 1) if n*scale <= 130), 1)
        end = QPointF(self.width()-26, self.height()-27)
        start = end - QPointF(length*scale, 0)
        painter.setPen(QPen(QColor("#abc5df"), 2))
        painter.drawLine(start, end)
        for position in (start, end):
            painter.drawLine(position-QPointF(0, 4), position+QPointF(0, 4))
        painter.drawText(QRectF(end.x()-150, end.y()-29, 150, 24), Qt.AlignRight, f"{length} mm")
        center = QPointF(78, self.height()-74)
        for axis, color, vector in zip("XYZ", ("#ff8275", "#63eaca", "#7ab6ff"), axes.T):
            direction = QPointF(float(vector[0]), float(vector[1]))
            painter.setPen(QPen(QColor(color), 2))
            painter.drawLine(center, center + direction*36)
            label = center + direction*50
            painter.drawText(QRectF(label.x()-10, label.y()-10, 20, 20), Qt.AlignCenter, axis)


class CloudPanel(QWidget):
    """Gazebo 수신 스레드는 최신 메시지만 보관하고, 화면 갱신은 Qt에서 처리한다."""
    def __init__(self):
        super().__init__()
        self.canvas = CloudCanvas()
        self.stream = None
        self.lock = Lock()
        self.subscription_id = None
        self.pending = None
        self.intrinsics = ()
        self.last_received = 0
        self.frame_time = 0
        self.filter_index = 0
        self.setting = None
        self.timer = QTimer(self)
        self.timer.timeout.connect(self.refresh)

        layout = QVBoxLayout(self)
        layout.setContentsMargins(20, 9, 20, 10)
        layout.setSpacing(6)
        layout.addWidget(QLabel(POINT_TOPIC, objectName="logSource"))
        self.status = QLabel("수신 대기", objectName="status")
        layout.addWidget(self.status)
        self.buttons = QButtonGroup(self)
        options = QHBoxLayout()
        for mode_index, mode in enumerate(MODES):
            button = QPushButton(mode, objectName="cameraMode")
            button.setCheckable(True)
            button.setChecked(mode == MODES[0])
            self.buttons.addButton(button, mode_index)
            options.addWidget(button)
        self.buttons.buttonClicked.connect(self.change_mode)
        layout.addLayout(options)

        counts = QGridLayout()
        counts.setVerticalSpacing(6)
        self.numbers = []
        for column, label in enumerate(("전체 칸", "유효한 점", "무효한 칸", "선택 영역")):
            counts.addWidget(QLabel(label, objectName="caption"), 0, column)
            number = QLabel("—", objectName="value")
            counts.addWidget(number, 1, column)
            self.numbers.append(number)
        layout.addLayout(counts)
        self.filters = QButtonGroup(self)
        filter_row = QHBoxLayout()
        for index, name in enumerate(FILTERS):
            button = QPushButton(name, objectName="cameraMode")
            button.setCheckable(True)
            button.setChecked(index == 0)
            self.filters.addButton(button, index)
            filter_row.addWidget(button)
        self.filters.idClicked.connect(self.change_filter)
        layout.addLayout(filter_row)
        self.distance_title = QLabel("연결 거리 선택    ·    검사 구역 높이 28 ~ 32 mm", objectName="logTitle")
        self.distance_title.hide()
        layout.addWidget(self.distance_title)
        self.settings_row = QWidget()
        preset_row = QHBoxLayout(self.settings_row)
        preset_row.setContentsMargins(0, 0, 0, 0)
        self.presets = QButtonGroup(self)
        for index in range(3):
            button = QPushButton(objectName="cameraMode")
            button.setCheckable(True)
            self.presets.addButton(button, index)
            preset_row.addWidget(button)
        self.presets.idClicked.connect(self.change_setting)
        self.settings_row.hide()
        layout.addWidget(self.settings_row)
        comparison = QHBoxLayout()
        self.summary = QLabel(objectName="model")
        comparison.addWidget(self.summary)
        self.original = QPushButton("원본 보기", objectName="logAction")
        self.original.setCheckable(True)
        self.original.toggled.connect(self.compare)
        self.original.hide()
        comparison.addWidget(self.original)
        layout.addLayout(comparison)
        self.count_title = QLabel("필터 적용 전 영역별 점 개수", objectName="logTitle")
        layout.addWidget(self.count_title)
        self.regions = QWidget()
        region_rows = QVBoxLayout(self.regions)
        region_rows.setContentsMargins(0, 0, 0, 0)
        region_rows.setSpacing(4)
        layout.addWidget(self.regions)
        self.region_counts = []
        for index, name in enumerate(REGION_NAMES):
            row = QHBoxLayout()
            dot = QLabel("●")
            dot.setStyleSheet(f"color: {COLORS[index]}")
            row.addWidget(dot)
            row.addWidget(QLabel(name))
            row.addStretch()
            count = QLabel("—", objectName="logSource")
            self.region_counts.append(count)
            row.addWidget(count)
            region_rows.addLayout(row)
        self.group_details = QLabel()
        self.group_details.hide()
        layout.addWidget(self.group_details)
        self.note = QLabel(objectName="caption")
        self.note.setWordWrap(True)
        layout.addWidget(self.note)
        layout.addStretch()
        layout.addWidget(QLabel("왼쪽 드래그   회전      오른쪽 드래그   이동      휠   확대·축소",
                                objectName="caption"))
        controls = QHBoxLayout()
        self.overhead = QPushButton("위에서 보기", objectName="cameraMode")
        self.overhead.clicked.connect(self.look_down)
        controls.addWidget(self.overhead)
        self.reset = QPushButton("시점 초기화", objectName="cameraMode")
        self.reset.clicked.connect(self.canvas.reset_view)
        controls.addWidget(self.reset)
        layout.addLayout(controls)
        self.display(None)

    def look_down(self):
        self.canvas.reset_view()
        self.canvas.yaw, self.canvas.elevation = 0, 90

    def change_mode(self, button):
        self.canvas.mode = button.text()
        self.canvas.reset_view()
        if self.canvas.mode == CLUSTER_MODE:
            self.look_down()
            self.change_filter(CLUSTER_FILTER)
            return
        if self.filter_index == CLUSTER_FILTER:
            self.change_filter(0)
            return
        self.display(self.canvas.frame)

    def change_filter(self, index):
        # 첫 필터를 고르는 순간의 프레임만 고정한다. 로봇은 멈추지 않는다.
        if index and self.canvas.frame is None:
            self.filters.button(0).setChecked(True)
            return
        with self.lock:
            self.filter_index = index
            self.pending = None
        # 객체 분리에서는 영역이 하나로 고정된다. 일반 필터와 섞거나 중복 적용하지 않는다.
        clustering = index == CLUSTER_FILTER
        for button in self.filters.buttons():
            button.setVisible(not clustering)
        self.distance_title.setVisible(clustering)
        self.group_details.setVisible(clustering)
        self.regions.setVisible(not clustering)
        self.count_title.setText("묶음별 점 개수" if clustering else "필터 적용 전 영역별 점 개수")
        if not clustering and self.canvas.mode == CLUSTER_MODE:
            self.buttons.button(0).setChecked(True)
            self.canvas.mode = MODES[0]
            self.canvas.reset_view()
        self.original.blockSignals(True)
        self.original.setChecked(False)
        self.original.blockSignals(False)
        self.original.setText("원본 보기")
        self.original.setVisible(bool(index))
        self.settings_row.setVisible(bool(index))
        if not index:
            self.filters.button(0).setChecked(True)
            self.setting = None
            self.last_received = 0
            self.display(None)
            self.status.setText("실시간 수신 대기")
            return
        for number, (label, _) in enumerate(PRESETS[index]):
            self.presets.button(number).setText(label)
        self.presets.button(0).setChecked(True)
        self.change_setting(0)

    def change_setting(self, index):
        self.setting = PRESETS[self.filter_index][index][1]
        if self.original.isChecked():
            self.original.setChecked(False)
        else:
            self.display(self.canvas.frame)

    def compare(self, original):
        self.original.setText("결과 보기" if original else "원본 보기")
        self.display(self.canvas.frame)

    def showEvent(self, event):
        super().showEvent(event)
        if self.stream is None:
            self.stream = GazeboNode()
            # 구독마다 별도 식별자를 발급해 이전 탭에서 늦게 도착한 데이터와 구분한다.
            with self.lock:
                self.subscription_id = object()
                self.pending = None
                self.intrinsics = ()
            self.stream.subscribe(CameraInfo, CAMERA_TOPIC, partial(self.settings, self.subscription_id))
            self.stream.subscribe(PointCloudPacked, POINT_TOPIC, partial(self.receive, self.subscription_id))
        self.timer.start(50)

    def hideEvent(self, event):
        self.timer.stop()
        with self.lock:
            self.subscription_id = None
            self.pending = None
            self.intrinsics = ()
        if self.stream is not None:
            self.stream.unsubscribe(POINT_TOPIC)
            self.stream.unsubscribe(CAMERA_TOPIC)
            self.stream = None
        self.change_filter(0)
        self.status.setText("수신 대기")
        super().hideEvent(event)

    def settings(self, subscription_id, message):
        with self.lock:
            if subscription_id is not self.subscription_id:
                return
            self.intrinsics = tuple(message.intrinsics.k) if (message.width, message.height) == (320, 240) else ()

    def receive(self, subscription_id, message):
        with self.lock:
            if subscription_id is self.subscription_id and not self.filter_index:
                self.pending = message

    def refresh(self):
        if self.filter_index:
            return
        with self.lock:
            message, self.pending = self.pending, None
            intrinsics = self.intrinsics
        if message is None:
            if self.last_received and time.monotonic() - self.last_received > 2:
                self.display(None)
                self.last_received = 0
                self.status.setText("점 데이터 수신 중단")
            return
        self.last_received = time.monotonic()
        try:
            frame = classify(message, intrinsics)
        except ValueError as error:
            self.display(None)
            self.status.setText(str(error))
            return
        stamp = message.header.stamp
        self.frame_time = stamp.sec + stamp.nsec/1e9
        self.status.setText(f"실시간     320 × 240      ·      시뮬레이션 {self.frame_time:.2f} 초")
        self.display(frame)

    def display(self, frame):
        active = 0 if self.original.isChecked() else self.filter_index
        self.canvas.set_frame(frame, active, self.setting)
        self.buttons.button(MODES.index(CLUSTER_MODE)).setEnabled(frame is not None)
        for index in range(1, len(FILTERS)):
            self.filters.button(index).setEnabled(frame is not None)
        if frame is None:
            self.summary.clear()
            self.note.clear()
            for label in self.numbers + self.region_counts:
                label.setText("—")
            return
        valid = len(frame.positions)
        before, after = len(self.canvas.original_points), len(self.canvas.points)
        for label, value in zip(self.numbers, (frame.total, valid, frame.total-valid, before)):
            label.setText(f"{value:,}")
        if self.filter_index == CLUSTER_FILTER:
            self.show_clusters(before)
            return
        if self.filter_index:
            self.status.setText(f"프레임 고정    ·    {self.frame_time:.2f} 초    ·    실시간 버튼으로 복귀")
            if self.original.isChecked():
                self.summary.setText(f"원본   {before:,}점")
            else:
                self.summary.setText(f"{before:,}점  →  {after:,}점    ({before-after:,}점 감소)" if before != after
                                     else f"{before:,}점  →  {after:,}점    (변화 없음)")
        else:
            self.summary.setText("필터를 선택하면 현재 프레임이 고정됩니다.")
        for label, count in zip(self.region_counts, np.bincount(frame.regions, minlength=len(COLORS))):
            label.setText(f"{count:,}")
        hints = {
            "전체": "높이와 위치로 영역을 추정합니다. 가려진 곳은 비어 있습니다.",
            "부품만": "카메라에서 보이는 윗면과 옆면입니다. 돌려서 뒷면과 비교하세요.",
            "윗면만": "‘위에서 보기’를 누르면 윗면의 점을 행과 열로 볼 수 있습니다.",
        }
        description = (hints[self.canvas.mode], "로봇 베이스 기준 Z가 선택한 범위에 있는 점만 남깁니다.",
                       "정육면체 한 칸에 들어온 점들을 평균 위치 한 점으로 바꿉니다.",
                       "반경 안에 자신을 제외한 이웃이 3개 미만이면 제거합니다.")
        self.note.setText(frame.part_status or description[self.filter_index])

    def show_clusters(self, count):
        """점 수와 묶음 수를 구분한다. 기대 개수는 분리 알고리즘에 전달하지 않는다."""
        self.status.setText(f"프레임 고정    ·    {self.frame_time:.2f} 초    ·    전체를 누르면 실시간 복귀")
        self.note.setText("두 점 사이의 거리가 설정값 이하면 연결합니다. 다른 점을 거쳐 이어져도 한 묶음입니다.")
        self.group_details.clear()
        if not count:
            self.summary.setText("검사 구역 윗면 수신 없음")
        elif self.original.isChecked():
            self.summary.setText(f"분리 전   ·   {count:,}점")
            self.group_details.setText("결과 보기를 누르면 묶음별로 색이 바뀝니다.")
        else:
            groups = self.canvas.groups
            self.summary.setText(f"기준 부품 3개    /    검출 {len(groups):,}묶음")
            rows = [f'<tr><td style="color:{color}">● &nbsp; 묶음 #{index}</td>'
                    f'<td align="right" style="color:#a4dafa">{len(group):,}점</td></tr>'
                    for index, (color, group) in enumerate(zip(GROUP_COLORS, groups), 1)]
            if len(groups) > len(rows):
                rows.append(f'<tr><td colspan="2">그 외 {len(groups)-len(rows):,}묶음</td></tr>')
            self.group_details.setText('<table width="100%" cellspacing="5">' + "".join(rows) + "</table>")
