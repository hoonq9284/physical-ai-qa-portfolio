"""Gazebo와 ROS 2의 수신 순서와 시간 변화를 실제 제어기 없이 재현한다."""
import time
import unittest
from unittest.mock import Mock, patch

from gz.msgs10.pose_v_pb2 import Pose_V
from sensor_msgs.msg import JointState

from automation.assessment import ObservationError
from automation.workcell import Workcell
from services.joints import HOME, JOINT_NAMES


class WorkcellTest(unittest.TestCase):
    def setUp(self):
        with patch("automation.workcell.GazeboNode"):
            self.cell = Workcell(Mock())
        self.cell.commands.get_subscription_count.return_value = 1
        self.cell.joints = HOME
        self.cell.joint_time = time.monotonic()

    def observe(self, milliseconds, missing=False):
        message = Pose_V()
        message.header.stamp.nsec = milliseconds * 1_000_000
        for name in ("orange_part", "left_finger", "right_finger"):
            if not missing or name != "left_finger":
                message.pose.add(name=name).position.z = 0.78
        self.cell.observe_world(message)

    def test_missing_and_duplicate(self):
        """손가락 누락과 같은 시각의 중복 표본은 새 관측으로 세지 않는다."""
        self.observe(200, missing=True)
        self.assertFalse(self.cell.frames)
        self.observe(300)
        self.observe(300)
        self.assertEqual(len(self.cell.frames), 1)
        self.assertAlmostEqual(self.cell.latest_frame().part[2], 780)

    def test_reset(self):
        """관측 도중 시뮬레이션 시계가 초기화되면 이전 회차의 표본을 버린다."""
        self.observe(300)
        with patch("automation.workcell.rclpy.spin_once",
                   side_effect=lambda node, timeout_sec: self.observe(10) if timeout_sec else None):
            with self.assertRaisesRegex(ObservationError, "시계 초기화"):
                self.cell.observe_for(0.1)
        self.assertEqual(len(self.cell.frames), 1)

    def test_timeout(self):
        """시뮬레이션 시간이 멈춘 경우 실제 시간 제한이 동작해야 한다."""
        self.observe(200)
        with patch.object(self.cell, "ready", return_value=True), \
                patch("automation.workcell.time.monotonic", side_effect=[0, 10]), \
                patch("automation.workcell.rclpy.spin_once"):
            with self.assertRaisesRegex(ObservationError, "시간 초과"):
                self.cell.observe_for(0.1)

    def test_pending_joints_after_service(self):
        """서비스 응답이 늦어도 대기 중인 관절 메시지를 먼저 읽어 준비 여부를 판단한다."""
        self.observe(100)
        self.cell.joint_time -= 1

        def receive(node, timeout_sec):
            if not timeout_sec:
                self.cell.observe_joints(JointState(name=list(JOINT_NAMES), position=[0.0] * 8))
            else:
                self.observe(200)

        with patch("automation.workcell.rclpy.spin_once", side_effect=receive):
            self.assertEqual(len(self.cell.observe_for(0.1)), 2)
        self.cell.joint_time -= 1
        with patch("automation.workcell.rclpy.spin_once"), self.assertRaises(ObservationError):
            self.cell.observe_for(0.1)
