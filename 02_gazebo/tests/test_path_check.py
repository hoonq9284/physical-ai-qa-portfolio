"""Gazebo를 구동하지 않고 같은 UR5e 충돌 형상으로 MoveIt 2의 경로 판정을 검증한다."""
import unittest

from automation.path_check import INTERVALS, inspect_paths, planning_scene, select_candidate


class TransferPathTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.paths = inspect_paths(190)

    def test_only_the_loaded_scene_has_the_part(self):
        # 두 환경 모두 펜스가 있어야 부품 등록 여부만 바꾼 실험이 된다.
        for with_part in (False, True):
            scene = planning_scene(190, with_part)
            self.assertTrue(scene.knows_frame_transform("fence"))
            self.assertEqual(scene.knows_frame_transform("orange_part"), with_part)

    def test_fence_is_independent_across_scenes(self):
        """다른 높이의 계획 환경을 새로 만들어도 앞서 생성한 펜스가 바뀌면 안 된다."""
        low = planning_scene(150, False)
        high = planning_scene(300, True)
        # 작업대 높이 750mm에 펜스 높이의 절반을 더한 값이 월드 기준 중심 높이다.
        self.assertAlmostEqual(low.get_frame_transform("fence")[2, 3], 0.825)
        self.assertAlmostEqual(high.get_frame_transform("fence")[2, 3], 0.900)
        inspect_paths(190)
        self.assertAlmostEqual(low.get_frame_transform("fence")[2, 3], 0.825)
        self.assertAlmostEqual(high.get_frame_transform("fence")[2, 3], 0.900)

    def test_midpoint_height_above_the_table(self):
        # 손가락은 2.89mm 위, 부품은 4.61mm 아래다. 월드 원점과 작업대 높이를 혼동하면 실패한다.
        middle = self.paths[0].samples[INTERVALS // 2]
        self.assertAlmostEqual(middle.finger_bottom - 190, 2.89, places=2)
        self.assertAlmostEqual(middle.part_bottom - 190, -4.61, places=2)
        self.assertFalse(middle.robot_collision)
        self.assertTrue(middle.loaded_collision)

    def test_endpoints_cannot_represent_the_path(self):
        # 출발과 도착에서도 부품 밑면은 펜스보다 낮다. 수평 위치가 달라 충돌하지 않는다.
        path = self.paths[0]
        self.assertEqual(len(path.samples), 201)
        for point, expected_y in ((path.samples[0], 133), (path.samples[-1], -170)):
            self.assertAlmostEqual(point.center_y, expected_y, places=3)
            self.assertLess(point.part_bottom, 190)
            self.assertFalse(point.loaded_collision)
        self.assertFalse(path.robot_collision)
        self.assertTrue(path.loaded_collision)

    def test_lowest_clear_candidate_requires_the_part(self):
        # 후보 순서가 달라져도 부품이 통과하는 가장 낮은 경로를 골라야 한다.
        self.assertEqual(select_candidate(reversed(self.paths)).increase, 30)
        self.assertEqual(select_candidate(inspect_paths(220)).increase, 60)
        self.assertEqual(select_candidate(inspect_paths(150)).increase, 0)

    def test_one_millimeter_change_across_the_part_bottom(self):
        # 두 조건 모두 손가락은 통과한다. 부품 밑면을 넘어선 조건에서만 충돌해야 한다.
        below, above = (inspect_paths(height)[0] for height in (185, 186))
        self.assertFalse(below.loaded_collision)
        self.assertTrue(above.loaded_collision)
        self.assertFalse(above.robot_collision)

    def test_no_fallback_to_a_colliding_path(self):
        # 가장 높인 경로도 막힌 경우 기본 경로로 되돌아가면 안 된다.
        blocked = inspect_paths(300)
        self.assertTrue(all(path.loaded_collision for path in blocked))
        self.assertIsNone(select_candidate(blocked))

    def test_invalid_fence_heights(self):
        # 실습 범위를 벗어나거나 정수 mm가 아닌 값으로는 계획 환경을 만들지 않는다.
        for height in (99, 321, 190.5, None):
            with self.subTest(height=height), self.assertRaises(ValueError):
                inspect_paths(height)
