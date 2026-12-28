"""수동 조작 창의 단위, 입력 범위, 관절 이름 매핑을 검증한다."""
import math
import unittest

from sensor_msgs.msg import JointState

from services.joints import HOME, JOINT_NAMES, make_trajectory, read_positions


class JointConversionTest(unittest.TestCase):
    def test_shuffled_feedback(self):
        """관절 상태가 뒤섞여 도착해도 1축 30도, 양쪽 손가락 합 40mm를 읽어야 한다."""
        # 수신 순서가 바뀌는 경우를 재현한다. 양쪽 변위를 다르게 주어 한쪽만 읽는 오류도 검출한다.
        positions = [math.pi / 6, -math.pi / 2, 0.0, 0.0, 0.0, 0.0, 0.015, 0.025]
        message = JointState(name=list(reversed(JOINT_NAMES)), position=positions[::-1])
        measured = read_positions(message)
        self.assertAlmostEqual(measured[0], 30)
        self.assertAlmostEqual(measured[1], -90)
        self.assertAlmostEqual(measured[-1], 40)

    def test_incomplete_feedback(self):
        """누락되거나 숫자가 아닌 관절 상태를 0도 도달로 표시하지 않는다."""
        for positions in ([0.0] * 7, [math.nan] + [0.0] * 7):
            self.assertIsNone(read_positions(JointState(name=list(JOINT_NAMES), position=positions)))

    def test_duplicate_feedback(self):
        """같은 축의 값이 두 번 오면 마지막 값으로 덮어쓰지 않고 표본을 거른다."""
        message = JointState(name=[*JOINT_NAMES, "left_slide"], position=[0.0] * 9)
        self.assertIsNone(read_positions(message))

    def test_target_units_and_duration(self):
        """90도 이동과 폭 40mm를 요청해 라디안, 한쪽 변위, 이동 시간을 확인한다."""
        command = make_trajectory(HOME, (90, -90, 90, -90, -90, 0, 40))
        point = command.points[0]
        self.assertEqual(command.joint_names[0], "shoulder_pan_joint")
        self.assertAlmostEqual(point.positions[0], math.pi / 2)
        self.assertEqual(list(point.positions[-2:]), [0.02, 0.02])
        self.assertEqual(point.time_from_start.sec, 3)

    def test_width_limits(self):
        """그리퍼 폭 경계 0mm와 80mm는 허용한다. 범위를 벗어난 값은 전송 전에 막는다."""
        for width in (0, 80):
            make_trajectory(HOME, (*HOME[:6], width))
        for width in (-1, 81, math.nan):
            with self.assertRaises(ValueError):
                make_trajectory(HOME, (*HOME[:6], width))
