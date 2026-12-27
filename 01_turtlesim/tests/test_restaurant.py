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
        layout = layout_with()
        self.assertEqual(serving_path(layout, (-4.68, 3.68)), [(0, 0), (-4.68, 3.68)])
        with self.assertRaises(ValueError):
            serving_path(layout, (-4.681, 0))

    def test_all_tables_and_floor_grid_are_reachable(self):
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
        layout = layout_with((2, 0))
        self.assertEqual(blocked(layout, (0, 0), (4, 0)), "table_1")
        self.assertEqual(blocked(layout, (4, 0), (0, 0)), "table_1")
        self.assertGreater(len(serving_path(layout, (4, 0))), 2)
        with self.assertRaises(ValueError):
            serving_path(layout, (2, 0))
        with self.assertRaises(ValueError):
            plan_for(parameters_for({"scenario": "forward", "layout": layout}))

    def test_clicked_table_selects_heading_in_shared_aisle(self):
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
        for x, y, heading in [(1.1, 0, 0), (2.9, 0, 180), (2, 0.9, -90), (2, -0.9, 90)]:
            plan = plan_for(
                parameters_for(
                    {"scenario": "delivery", "layout": layout_with((2, 0)), "target_x": x, "target_y": y}
                )
            )
            self.assertEqual((plan["table_number"], plan["heading"]), (1, heading))

    def test_feedback_controller_reaches_goals_without_touching_tables(self):
        # 독립적인 단순 운동 모델로 20 ms마다 명령을 적분한다. 여유 폭은 매번 확인한다.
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
        with self.assertRaises(ValueError):
            choose_crossing(
                parameters_for(
                    {"scenario": "delivery", "obstacle": True, "target_x": 0.2, "target_y": 0}
                ),
                plan={"path": [(0, 0), (0.2, 0)]},
            )

    def test_colliding_before_return_cannot_pass(self):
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
        layout = layout_with((1, 0), (2.8, 0))
        first = table_plan(layout, 1, "right")
        second = table_plan(layout, 2, "left")
        self.assertAlmostEqual(math.dist(first["path"][-1], second["path"][-1]), 0)
        self.assertEqual(abs(first["heading"] - second["heading"]), 180)

    def test_random_target_recomputed_from_selection_not_measured_endpoint(self):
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
