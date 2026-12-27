"""ROS 2 없이 매장 배치, 경로 탐색, 주행 제어 및 관측 결과의 판정을 확인한다."""

import math
import sys
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "automation"))
sys.path.insert(0, str(ROOT / "services" / "controller"))
from crossing import choose_crossing, eligible_table_plans, select_table
from evaluation import evaluate_run, verdict
from navigation import Navigator
from restaurant import BUFFER, blocked, check_layout, plan_for, serving_path, table_plan
from scenarios import DEFINITIONS, parameters_for


def layout_with(*points):
    return {"width": 10, "height": 8, "tables": [{"x": x, "y": y} for x, y in points]}


class RestaurantTests(unittest.TestCase):
    def test_exact_aisle_and_wall_limits(self):
        # 폭 0.8 m 통로와 벽에서 0.8 m 떨어진 테이블은 배치할 수 있어야 한다.
        # 경계 배치를 먼저 허용한 뒤 간격을 줄인다. 출발대 침범, 잘못된 좌표와 매장 크기도 각각 거절하는지 확인한다.
        check_layout(layout_with((1.9, 0), (3.7, 0)))
        for layout in [
            layout_with((1.91, 0), (3.7, 0)),
            layout_with((3.701, 0)),
            layout_with((0, 0)),
            layout_with((1, 1), (1, 1)),
            layout_with((False, 2)),
            layout_with((math.nan, 0)),
            {**layout_with(), "height": 10.1},
            {**layout_with(), "width": 3.9},
        ]:
            with self.subTest(layout=layout), self.assertRaises(ValueError):
                check_layout(layout)

    def test_free_floor_and_both_sides_of_wall_limit(self):
        # 빈 매장에서 로봇 중심은 벽과 0.32 m 이상 떨어져야 한다.
        # 가로 10 m인 매장의 왼쪽 끝에서 목표 X를 −4.68 m와 −4.681 m로 바꾼다. 첫 좌표로만 직행할 수 있다.
        layout = layout_with()
        self.assertEqual(serving_path(layout, (-4.68, 3.68)), [(0, 0), (-4.68, 3.68)])
        with self.assertRaises(ValueError):
            serving_path(layout, (-4.681, 0))

    def test_all_tables_and_floor_grid_are_reachable(self):
        # 기본 매장 안에서 통행 가능한 바닥과 테이블의 네 면에 접근할 수 있어야 한다.
        # 0.5 m 간격의 격자와 각 테이블의 정차 지점을 순회한다. 막힌 목표를 제외하고 도착점과 경로의 각 선분을 검사한다.
        layout = DEFINITIONS["layout"]
        points = [(x / 2, y / 2) for x in range(-9, 10) for y in range(-7, 8)]
        for table in layout["tables"]:
            points.extend(
                (table["x"] + x, table["y"] + y) for x, y in [(0, 0.9), (0, -0.9), (0.9, 0), (-0.9, 0)]
            )
        for goal in points:
            if blocked(layout, goal, goal, BUFFER):
                continue
            path = serving_path(layout, goal)
            self.assertEqual(path[0], (0, 0))
            self.assertEqual(path[-1], goal)
            for index, end in enumerate(path[1:]):
                self.assertIsNone(blocked(layout, path[index], end, BUFFER))

    def test_detour_and_fixed_motion_cannot_cut_through_table(self):
        # 직선 경로 한가운데 테이블이 있으면 주행 방식에 맞게 처리해야 한다.
        # 출발점과 목표 사이에 테이블을 놓고 양방향 충돌을 확인한다. 서빙은 우회하고 고정 경로는 거절해야 한다.
        layout = layout_with((2, 0))
        self.assertEqual(blocked(layout, (0, 0), (4, 0)), "table_1")
        self.assertEqual(blocked(layout, (4, 0), (0, 0)), "table_1")
        self.assertGreater(len(serving_path(layout, (4, 0))), 2)
        with self.assertRaises(ValueError):
            serving_path(layout, (2, 0))
        with self.assertRaises(ValueError):
            plan_for(parameters_for({"scenario": "forward", "layout": layout}))

    def test_clicked_table_selects_heading_in_shared_aisle(self):
        # 같은 통로에 멈추더라도 클릭한 테이블에 따라 바라볼 방향이 달라진다.
        # 정차점을 고정하고 1·2번을 각각 선택해 180°와 0°를 대조한다. 위치와 맞지 않는 번호나 잘못된 입력은 거절한다.
        layout = dict(layout_with((-1.8, 2), (0, 2), (1.8, 2)), width=6.2)
        request = {"scenario": "delivery", "layout": layout, "target_x": -0.9, "target_y": 2}
        for number, heading in [(1, 180), (2, 0)]:
            plan = plan_for(parameters_for(dict(request, table_number=number)))
            self.assertEqual(plan["table_number"], number)
            self.assertEqual(plan["heading"], heading)
        for number in [0, False, 1.5, 3, 4]:
            with self.subTest(number=number), self.assertRaises(ValueError):
                plan_for(parameters_for(dict(request, table_number=number)))
        with self.assertRaises(ValueError):
            parameters_for({"scenario": "delivery", "random_table": True, "table_number": 1})

    def test_table_service_faces_customer(self):
        # 서빙 로봇은 도착 후 손님 쪽을 바라봐야 한다.
        # 한 테이블의 서로 다른 정차 지점을 지정한다. 경로 계획에서 테이블 번호와 최종 방향을 함께 비교한다.
        for x, y, heading in [(1.1, 0, 0), (2.9, 0, 180), (2, 0.9, -90), (2, -0.9, 90)]:
            plan = plan_for(
                parameters_for(
                    {"scenario": "delivery", "layout": layout_with((2, 0)), "target_x": x, "target_y": y}
                )
            )
            self.assertEqual((plan["table_number"], plan["heading"]), (1, heading))

    def test_feedback_controller_reaches_goals_without_touching_tables(self):
        # 우회와 감속을 반복해도 로봇이 테이블에 닿지 않고 목표에 도착해야 한다.
        # 20 ms마다 명령으로 다음 위치를 계산해 이동 선분의 충돌을 검사한다. 1,500회 안에 주행을 끝내고 오차는 3 cm 미만이어야 한다.
        for target in [(4, 3), (-4, -3), (0, 0), (4.68, -3.68), (-4.68, 3.68), (2, 1.4)]:
            parameters = parameters_for(
                {"scenario": "delivery", "target_x": target[0], "target_y": target[1], "linear_speed": 2}
            )
            plan = plan_for(parameters)
            robot = Navigator(parameters, plan)
            position, heading = (0, 0), 0
            for tick in range(1500):
                _, speed, rotation = robot.command(position, heading, tick * 0.02)
                after = (
                    position[0] + 0.02 * speed * math.cos(heading),
                    position[1] + 0.02 * speed * math.sin(heading),
                )
                self.assertIsNone(blocked(parameters["layout"], position, after))
                position, heading = after, heading + 0.02 * rotation
                if robot.finished_at is not None:
                    break
            self.assertIsNotNone(robot.finished_at, target)
            self.assertLess(math.dist(position, target), 0.03)

    def test_short_route_cannot_guarantee_crossing(self):
        # 횡단을 시험할 공간이 없는 경로는 실행 전에 걸러야 한다.
        # 길이 0.2 m인 서빙 경로로 보행자 배치를 요청한다. 정지 거리를 확보할 수 없으므로 예외가 발생해야 한다.
        with self.assertRaises(ValueError):
            choose_crossing(
                parameters_for(
                    {"scenario": "delivery", "obstacle": True, "target_x": 0.2, "target_y": 0}
                ),
                plan={"path": [(0, 0), (0.2, 0)]},
            )

    def test_colliding_before_return_cannot_pass(self):
        # 도착 지점이 정확해도 도중 충돌과 정차 중 움직임은 실패다.
        # 정상 기록에 테이블을 가로지르는 이동, 오래된 자세, 정차 중 속도를 하나씩 적용해 실패·보류·실패를 확인한다.
        parameters = parameters_for(
            {"scenario": "delivery", "layout": layout_with((2, 0)), "target_x": 0, "target_y": 0}
        )
        samples = [
            {
                "elapsed_seconds": index * 0.02,
                "horizontal_position": 0,
                "vertical_position": 0,
                "heading_degrees": 0,
                "commanded_forward_speed": 0,
                "commanded_radians_per_second": 0,
                "measured_linear_speed": 0,
                "measured_angular_speed": 0,
            }
            for index in range(51)
        ]
        record = {"parameters": parameters, "status": "completed", "samples": samples}
        self.assertEqual(verdict(evaluate_run(record)), "PASS")
        samples[3]["horizontal_position"] = 4
        report = evaluate_run(record)
        self.assertEqual(report["safety"]["collision"], "table_1")
        self.assertEqual(verdict(report), "FAIL")
        samples[3]["horizontal_position"] = 0
        samples[3]["pose_age_seconds"] = 0.081
        self.assertEqual(verdict(evaluate_run(record)), "INCOMPLETE")
        samples[3]["pose_age_seconds"] = 0.08
        samples[-2]["measured_linear_speed"] = 0.01
        self.assertEqual(verdict(evaluate_run(record)), "FAIL")

    def test_random_delivery_excludes_coordinates_and_needs_tables(self):
        # 랜덤 주행에서 테이블 선택과 고정 좌표가 동시에 적용되면 안 된다.
        # 기본 요청에서 좌표가 빠지는지 본다. 직접 지정한 좌표, 빈 매장, 잘못된 옵션이나 다른 주행 종류는 거절한다.
        request = {"scenario": "delivery", "random_table": True}
        parameters = parameters_for(request)
        self.assertNotIn("target_x", parameters)
        self.assertNotIn("target_y", parameters)
        for invalid in (
            {"target_x": 1},
            {"target_y": 2},
            {"layout": layout_with()},
            {"random_table": 1},
            {"scenario": "forward"},
        ):
            with self.assertRaises(ValueError):
                parameters_for({**request, **invalid})

    def test_random_selection_changes_table_when_possible(self):
        # 선택지가 여럿일 때는 직전 테이블을 건너뛰고 한 개뿐일 때는 재사용한다.
        # 테이블 두 개와 한 개의 경우를 나눠 번호를 비교한다. 각 정차점은 테이블 중심에서 0.9 m 떨어져야 한다.
        parameters = parameters_for(
            {"scenario": "delivery", "random_table": True, "layout": layout_with((-2, 0), (2, 0))}
        )
        plans = eligible_table_plans(parameters)
        self.assertEqual([plan["table_number"] for plan in plans], [1, 2])
        self.assertEqual(select_table(plans, 1)["table_number"], 2)
        self.assertEqual(select_table(plans, 2)["table_number"], 1)
        self.assertEqual(select_table(plans[:1], 1)["table_number"], 1)
        for plan in plans:
            table = parameters["layout"]["tables"][plan["table_number"] - 1]
            self.assertAlmostEqual(math.dist(plan["path"][-1], (table["x"], table["y"])), 0.9)

    def test_random_obstacle_uses_only_paths_with_crossing_room(self):
        # 보행자 옵션을 켜면 횡단 공간을 마련할 수 있는 테이블만 후보가 된다.
        # 후보마다 횡단 위치가 정해지는지 확인한다. 짧은 경로만 있는 매장에서는 횡단 관련 오류가 나야 한다.
        parameters = parameters_for({"scenario": "delivery", "random_table": True, "obstacle": True})
        plans = eligible_table_plans(parameters)
        self.assertGreater(len(plans), 0)
        self.assertLess(len(plans), len(parameters["layout"]["tables"]))
        for plan in plans:
            self.assertIsNotNone(choose_crossing(parameters, plan=plan))
        parameters["layout"] = layout_with((1, 0))
        with self.assertRaisesRegex(ValueError, "횡단"):
            eligible_table_plans(parameters)

    def test_shared_stop_position_faces_selected_table(self):
        # 서로 마주 보는 두 테이블의 정차 좌표가 겹쳐도 손님 방향을 구분해야 한다.
        # 1번 오른쪽과 2번 왼쪽 경로를 계산한다. 두 종점 간 거리는 0이고 방향은 180° 달라야 한다.
        layout = layout_with((1, 0), (2.8, 0))
        first = table_plan(layout, 1, "right")
        second = table_plan(layout, 2, "left")
        self.assertAlmostEqual(math.dist(first["path"][-1], second["path"][-1]), 0)
        self.assertEqual(abs(first["heading"] - second["heading"]), 180)

    def test_random_target_recomputed_from_selection_not_measured_endpoint(self):
        # 랜덤 주행도 배치와 선택한 테이블의 면으로 기대 위치를 독립적으로 계산한다.
        # 목표를 고정한 채 실측 종점만 바꾸면 실패해야 한다. 존재하지 않는 테이블 번호를 넣으면 검증을 거절한다.
        parameters = parameters_for(
            {"scenario": "delivery", "layout": layout_with((2, 0)), "random_table": True}
        )
        plan = table_plan(parameters["layout"], 1, "left")
        samples = [
            {
                "elapsed_seconds": index * 0.02,
                "horizontal_position": 1.1,
                "vertical_position": 0,
                "heading_degrees": 0,
                "commanded_forward_speed": 0,
                "commanded_radians_per_second": 0,
                "measured_linear_speed": 0,
                "measured_angular_speed": 0,
            }
            for index in range(31)
        ]
        record = {"parameters": parameters, "status": "completed", "plan": plan, "samples": samples}
        report = evaluate_run(record)
        self.assertEqual(report["table_number"], 1)
        self.assertEqual(report["checkpoints"][0]["verdict"], "PASS")
        samples[-1]["horizontal_position"] = 0.7
        self.assertEqual(verdict(evaluate_run(record)), "FAIL")
        plan["table_number"] = 3
        with self.assertRaises(ValueError):
            evaluate_run(record)
