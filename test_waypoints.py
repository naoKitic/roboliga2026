# -*- coding: utf-8 -*-
"""
Tests for Waypoint.line_of_sight, find_path and find_next.

Run on a laptop (no robot needed):
    python3 -m unittest test_waypoints -v
"""

import sys
import types
import unittest

# config.py imports ev3dev2, which only exists on the robot.
# Stub it out so the tests run on a normal computer.
if "ev3dev2" not in sys.modules:
    ev3dev2 = types.ModuleType("ev3dev2")
    motor = types.ModuleType("ev3dev2.motor")
    for name in ("LargeMotor", "MediumMotor", "OUTPUT_A", "OUTPUT_B", "OUTPUT_C", "OUTPUT_D"):
        setattr(motor, name, object())
    ev3dev2.motor = motor
    sys.modules["ev3dev2"] = ev3dev2
    sys.modules["ev3dev2.motor"] = motor

from waypoints import Waypoint
from util_classes import Point


def P(x, y):
    return Point({"x": x, "y": y})


def coords(path):
    return None if path is None else [(p.x, p.y) for p in path]


def make_path(*cells):
    return [P(x, y) for x, y in cells]


def make_wp(obstacles=()):
    """Empty 7x4 board with tree cells (-1) at the given (x, y) cells."""
    wp = Waypoint()
    for x, y in obstacles:
        wp.board[y][x] = -1
    return wp


class TestLineOfSight(unittest.TestCase):

    def test_same_cell(self):
        self.assertTrue(make_wp().line_of_sight(P(2, 2), P(2, 2)))

    def test_straight_lines_empty_board(self):
        wp = make_wp()
        self.assertTrue(wp.line_of_sight(P(0, 0), P(6, 0)))
        self.assertTrue(wp.line_of_sight(P(3, 0), P(3, 3)))
        self.assertTrue(wp.line_of_sight(P(6, 3), P(0, 3)))  # reversed direction

    def test_diagonal_empty_board(self):
        wp = make_wp()
        self.assertTrue(wp.line_of_sight(P(0, 0), P(3, 3)))
        self.assertTrue(wp.line_of_sight(P(6, 0), P(3, 3)))
        self.assertTrue(wp.line_of_sight(P(0, 0), P(6, 3)))  # non-45 deg

    def test_straight_line_blocked(self):
        wp = make_wp(obstacles=[(3, 0)])
        self.assertFalse(wp.line_of_sight(P(0, 0), P(6, 0)))

    def test_diagonal_blocked_in_middle(self):
        wp = make_wp(obstacles=[(1, 1)])
        self.assertFalse(wp.line_of_sight(P(0, 0), P(2, 2)))

    def test_cherry_is_obstacle_too(self):
        wp = make_wp()
        wp.board[1][1] = -2
        self.assertFalse(wp.line_of_sight(P(0, 0), P(2, 2)))

    def test_construction_material_is_not_obstacle(self):
        wp = make_wp()
        wp.board[1][1] = 1
        wp.board[2][2] = 2
        self.assertTrue(wp.line_of_sight(P(0, 0), P(3, 3)))

    def test_no_squeeze_between_two_obstacles(self):
        wp = make_wp(obstacles=[(1, 0), (0, 1)])
        self.assertFalse(wp.line_of_sight(P(0, 0), P(1, 1)))

    def test_corner_graze_one_side_is_blocked(self):
        # Strict rule: even one obstacle beside the corner blocks the diagonal
        wp = make_wp(obstacles=[(1, 0)])
        self.assertFalse(wp.line_of_sight(P(0, 0), P(1, 1)))
        wp = make_wp(obstacles=[(0, 1)])
        self.assertFalse(wp.line_of_sight(P(0, 0), P(1, 1)))

    def test_shallow_line_passes_through_crossed_cells(self):
        # (0,0)->(2,1) passes through (1,0) and (1,1) (centre crosses y=0.5 at x=1)
        self.assertFalse(make_wp(obstacles=[(1, 0)]).line_of_sight(P(0, 0), P(2, 1)))
        self.assertFalse(make_wp(obstacles=[(1, 1)]).line_of_sight(P(0, 0), P(2, 1)))
        # ...but not through (0,1) or (2,0)
        self.assertTrue(make_wp(obstacles=[(0, 1), (2, 0)]).line_of_sight(P(0, 0), P(2, 1)))

    def test_symmetric(self):
        wp = make_wp(obstacles=[(2, 1), (4, 2)])
        for a in [(0, 0), (6, 3), (1, 3), (5, 0)]:
            for b in [(0, 3), (6, 0), (3, 3), (3, 0)]:
                self.assertEqual(
                    wp.line_of_sight(P(*a), P(*b)),
                    wp.line_of_sight(P(*b), P(*a)),
                    msg="asymmetric for %s <-> %s" % (a, b),
                )


class TestFindPath(unittest.TestCase):

    def assertDrivable(self, wp, path, start, end):
        self.assertEqual(coords(path)[0], start)
        self.assertEqual(coords(path)[-1], end)
        for a, b in zip(path, path[1:]):
            self.assertTrue(wp.line_of_sight(a, b),
                            "leg %s -> %s crosses an obstacle" % ((a.x, a.y), (b.x, b.y)))

    def test_same_cell(self):
        self.assertEqual(coords(make_wp().find_path(P(2, 2), P(2, 2))), [(2, 2)])

    def test_open_board_is_one_straight_leg(self):
        self.assertEqual(coords(make_wp().find_path(P(0, 0), P(6, 3))), [(0, 0), (6, 3)])

    def test_obstacle_forces_one_corner(self):
        wp = make_wp(obstacles=[(1, 1)])
        path = wp.find_path(P(0, 0), P(2, 2))
        self.assertDrivable(wp, path, (0, 0), (2, 2))
        self.assertEqual(len(path), 3)

    def test_around_a_wall(self):
        # Wall of trees at x=3, y=0..2; must go under it via y=3
        wp = make_wp(obstacles=[(3, 0), (3, 1), (3, 2)])
        path = wp.find_path(P(0, 0), P(6, 0))
        self.assertDrivable(wp, path, (0, 0), (6, 0))
        self.assertTrue(any(y == 3 for _, y in coords(path)))

    def test_picks_shorter_side_bfs_used_to_miss(self):
        # Old BFS + simplify drove (5,2)->(1,2)->(1,0) = 6.0 cells
        wp = make_wp(obstacles=[(0, 0), (2, 1), (0, 3), (4, 3)])
        path = wp.find_path(P(5, 2), P(1, 0))
        self.assertDrivable(wp, path, (5, 2), (1, 0))
        self.assertLess(wp.calc_path_dist(path), 5.0)

    def test_unreachable_and_off_board(self):
        wp = make_wp(obstacles=[(1, 0), (1, 1), (1, 2), (1, 3)])
        self.assertIsNone(wp.find_path(P(0, 0), P(6, 0)))
        self.assertIsNone(wp.find_path(P(0, 0), P(1, 0)))     # goal is a tree
        self.assertIsNone(wp.find_path(P(7, 0), P(6, 0)))     # start off the board

    def test_start_on_obstacle_can_leave(self):
        wp = make_wp(obstacles=[(0, 0)])
        path = wp.find_path(P(0, 0), P(3, 0))
        self.assertEqual(coords(path), [(0, 0), (3, 0)])
        self.assertEqual(wp.board[0][0], -1)    # board restored


class TestFindNext(unittest.TestCase):

    def test_picks_block_and_plans_both_legs(self):
        from config import ROBOT_ID
        wp = Waypoint()
        wp.update({
            "robots": {ROBOT_ID: {"position": {"x": 300, "y": 300}, "dir": 0}},
            "objects": {
                "construction_material": {
                    "far": {"id": "far", "type": "wood", "position": {"x": 300, "y": 1800}},
                    "near": {"id": "near", "type": "wood", "position": {"x": 2300, "y": 800}},
                },
                "trees": {"t": {"id": "t", "type": "cherry", "position": {"x": 1300, "y": 300}}},
            },
        })
        to_block = wp.get_path()
        to_base = wp.get_path()
        self.assertEqual(wp.next_block["id"], "near")
        self.assertEqual(coords(to_block)[0], (0, 0))
        self.assertEqual(coords(to_block)[-1], (4, 1))
        self.assertEqual(coords(to_base)[0], (4, 1))
        self.assertIn(coords(to_base)[-1], [(6, 1), (6, 2)])
        self.assertNotIn((2, 0), coords(to_block))


class TestWithUpdate(unittest.TestCase):

    def test_update_marks_trees_and_find_path_avoids_them(self):
        wp = Waypoint()
        # Tree around world coords (850, 850) -> cell (1, 1)
        from config import ROBOT_ID
        wp.update({
            "robots": {ROBOT_ID: {"position": {"x": 300, "y": 300}, "dir": 0}},
            "objects": {
                "construction_material": {},
                "trees": {"t1": {"id": "t1", "type": "cherry", "position": {"x": 850, "y": 850}}},
            },
        })
        self.assertEqual(wp.board[1][1], -2)
        path = wp.find_path(P(0, 0), P(2, 2))
        self.assertNotIn((1, 1), coords(path))
        for a, b in zip(path, path[1:]):
            self.assertTrue(wp.line_of_sight(a, b))


if __name__ == "__main__":
    unittest.main(verbosity=2)
