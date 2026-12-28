"""Gazebo 옆에서 사용하는 ROS 2 수동 조작 노드. 수신한 관절값만 ‘실제’에 표시한다."""
import time
from uuid import uuid4

import rclpy
from PyQt5.QtCore import Qt
from PyQt5.QtWidgets import (QGridLayout, QHBoxLayout, QLabel,
                             QPushButton, QSpinBox, QVBoxLayout, QWidget)
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectory

from services.joints import HOME, LIMITS, make_trajectory, read_positions


class ManualControl(QWidget):
    def __init__(self, node):
        super().__init__()
        self.node = node
        self.locked = True
        self.publisher = node.create_publisher(
            JointTrajectory, "/workcell/manual", 1)
        node.create_subscription(JointState, "/joint_states", self.observe, qos_profile_sensor_data)
        self.current = None
        self.last_received = 0
        self.sent_target = None
        self.deadline = 0
        self.request_token = None
        self.rejection = None
        self.inputs = []
        self.measurements = []
        self.build_panel()

    def build_panel(self):
        layout = QVBoxLayout(self)
        layout.setContentsMargins(20, 10, 20, 10)
        layout.setSpacing(6)
        layout.addWidget(QLabel("관절 수동 조작", objectName="title"))
        self.status = QLabel("상태 수신 대기", objectName="status")
        layout.addWidget(self.status)
        layout.addSpacing(4)
        grid = QGridLayout()
        grid.setVerticalSpacing(8)
        grid.setHorizontalSpacing(6)
        layout.addLayout(grid)
        grid.addWidget(QLabel("관절", objectName="caption"), 0, 0)
        grid.addWidget(QLabel("목표값", objectName="caption"), 0, 1, 1, 3, Qt.AlignCenter)
        grid.addWidget(QLabel("실제값", objectName="caption"), 0, 4, Qt.AlignRight)
        names = ("1   베이스", "2   어깨", "3   팔꿈치", "4   손목 1", "5   손목 2", "6   손목 3", "그리퍼 폭")
        for row, (name, limits) in enumerate(zip(names, LIMITS), 1):
            grid.addWidget(QLabel(name), row, 0)
            field = QSpinBox()
            field.setButtonSymbols(QSpinBox.NoButtons)
            field.setRange(*limits)
            field.setSingleStep(5)
            field.setSuffix("°" if row <= 6 else " mm")
            field.setAlignment(Qt.AlignCenter)
            field.setFixedSize(90, 35)
            self.inputs.append(field)
            grid.addWidget(field, row, 2)
            for column, symbol, change in [(1, "−", field.stepDown), (3, "+", field.stepUp)]:
                button = QPushButton(symbol, objectName="step")
                button.setFixedSize(32, 35)
                button.clicked.connect(change)
                button.clicked.connect(field.lineEdit().deselect)
                grid.addWidget(button, row, column)
            measurement = QLabel("—", objectName="value")
            measurement.setMinimumWidth(83)
            measurement.setAlignment(Qt.AlignRight | Qt.AlignVCenter)
            self.measurements.append(measurement)
            grid.addWidget(measurement, row, 4, Qt.AlignRight)
        layout.addStretch()
        layout.addWidget(QLabel("목표값을 바꾼 뒤 실행하세요.\n충돌 회피가 없는 시뮬레이션입니다.", objectName="caption"))
        buttons = QHBoxLayout()
        self.reset = QPushButton("초기 자세 복귀")
        self.reset.clicked.connect(self.return_home)
        self.execute = QPushButton("이동 실행", objectName="execute")
        self.execute.clicked.connect(self.send)
        for button in (self.reset, self.execute):
            button.setFixedHeight(48)
            button.setEnabled(False)
            buttons.addWidget(button)
        layout.addLayout(buttons)

    def observe(self, message):
        measured = read_positions(message)
        if measured is None:
            return
        # 화면을 재시작해도 이전에 로봇을 이동시킨 자세로 입력란을 채운다.
        if self.current is None:
            self.set_inputs(measured)
        self.current = measured
        self.last_received = time.monotonic()

    def set_inputs(self, values):
        for field, value in zip(self.inputs, values):
            field.setValue(round(value))

    def return_home(self):
        self.set_inputs(HOME)
        self.send()

    def send(self):
        if self.locked or self.current is None or time.monotonic() - self.last_received > 1:
            return
        self.sent_target = tuple(field.value() for field in self.inputs)
        command = make_trajectory(self.current, self.sent_target)
        # 요청을 보낸 화면에서만 거절을 표시한다. 러너가 제어기에 전달하기 전 식별자를 제거한다.
        self.request_token = uuid4().hex
        self.rejection = None
        command.header.frame_id = self.request_token
        self.publisher.publish(command)
        self.reset.setEnabled(False)
        self.execute.setEnabled(False)
        self.deadline = time.monotonic() + command.points[0].time_from_start.sec + 3

    def refresh(self, available_for_manual):
        # 센서 데이터는 최근 표본만 남는다. 정지된 통신을 정상 도달로 판정하지 않는다.
        for _ in range(qos_profile_sensor_data.depth):
            rclpy.spin_once(self.node, timeout_sec=0)
        now = time.monotonic()
        connected = now - self.last_received < 1 and self.publisher.get_subscription_count() > 0
        moving = False
        if not connected or self.current is None:
            self.status.setText("관절 데이터와 제어기 연결 대기")
            for label in self.measurements:
                label.setText("—")
        else:
            for index, (label, value) in enumerate(zip(self.measurements, self.current)):
                unit = "°" if index < 6 else " mm"
                label.setText(f"{value if abs(value) >= 0.05 else 0:.1f}{unit}")
            self.status.setText("●  관절 상태 수신 중")
            edited = tuple(field.value() for field in self.inputs)
            if self.sent_target is not None:
                # 화면 표시용 도달 기준. 각도 0.2도, 그리퍼 폭 0.2mm 이내를 모두 확인한다.
                reached = all(abs(value - goal) <= 0.2 for value, goal in zip(self.current, self.sent_target))
                if reached:
                    self.status.setText("●  목표 도달" if edited == self.sent_target else "실행 전 · 목표값 변경")
                elif now >= self.deadline:
                    self.status.setText("목표 미도달 · 실제값을 확인하세요")
                else:
                    moving = True
                    self.status.setText("●  이동 중")
            elif any(abs(goal - value) > 0.2 for goal, value in zip(edited, self.current)):
                self.status.setText("실행 전 · 목표값 변경")
        available = available_for_manual and connected and self.current is not None and not moving
        self.locked = not available
        self.execute.setEnabled(available)
        self.reset.setEnabled(available)
