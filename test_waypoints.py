# -*- coding: utf-8 -*-
"""
Tests for Waypoint.line_of_sight / simplify_path (and how they work with find_path).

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


class TestSimplifyNoDiagonals(unittest.TestCase):

    def test_none_and_short_paths(self):
        wp = make_wp()
        self.assertIsNone(wp.simplify_path(None, allow_diagonals=False))
        self.assertEqual(coords(wp.simplify_path(make_path((0, 0)), False)), [(0, 0)])
        self.assertEqual(
            coords(wp.simplify_path(make_path((0, 0), (1, 0)), False)), [(0, 0), (1, 0)]
        )

    def test_straight_line_keeps_only_ends(self):
        path = make_path((0, 0), (1, 0), (2, 0), (3, 0), (4, 0))
        self.assertEqual(coords(make_wp().simplify_path(path, False)), [(0, 0), (4, 0)])

    def test_L_shape_keeps_corner(self):
        path = make_path((0, 0), (1, 0), (2, 0), (2, 1), (2, 2))
        self.assertEqual(
            coords(make_wp().simplify_path(path, False)), [(0, 0), (2, 0), (2, 2)]
        )

    def test_staircase_keeps_every_turn(self):
        path = make_path((0, 0), (1, 0), (1, 1), (2, 1), (2, 2))
        self.assertEqual(coords(make_wp().simplify_path(path, False)), coords(path))

    def test_ignores_obstacles(self):
        # This mode never shortcuts, so obstacles must not change anything
        path = make_path((0, 0), (1, 0), (2, 0), (2, 1))
        self.assertEqual(
            coords(make_wp(obstacles=[(1, 1)]).simplify_path(path, False)),
            [(0, 0), (2, 0), (2, 1)],
        )


class TestSimplifyDiagonals(unittest.TestCase):

    def assertValidSimplification(self, wp, original, simplified):
        """Keeps both ends, keeps order, and every leg is drivable."""
        self.assertEqual(coords(simplified)[0], coords(original)[0])
        self.assertEqual(coords(simplified)[-1], coords(original)[-1])
        orig = coords(original)
        idx = [orig.index(c) for c in coords(simplified)]
        self.assertEqual(idx, sorted(idx), "nodes out of order")
        for a, b in zip(simplified, simplified[1:]):
            self.assertTrue(
                wp.line_of_sight(a, b),
                "leg %s -> %s crosses an obstacle" % ((a.x, a.y), (b.x, b.y)),
            )

    def test_none_and_short_paths(self):
        wp = make_wp()
        self.assertIsNone(wp.simplify_path(None))
        self.assertEqual(coords(wp.simplify_path(make_path((0, 0)))), [(0, 0)])

    def test_staircase_becomes_one_diagonal(self):
        wp = make_wp()
        path = make_path((0, 0), (1, 0), (1, 1), (2, 1), (2, 2), (3, 2), (3, 3))
        result = wp.simplify_path(path)
        self.assertEqual(coords(result), [(0, 0), (3, 3)])

    def test_L_shape_on_empty_board_becomes_straight(self):
        wp = make_wp()
        path = make_path((0, 0), (1, 0), (2, 0), (3, 0), (3, 1), (3, 2))
        self.assertEqual(coords(wp.simplify_path(path)), [(0, 0), (3, 2)])

    def test_obstacle_forces_corner(self):
        #   . . . .      S = (0,0), E = (2,2), X = tree at (1,1)
        #   . X . .
        #   . . . .
        wp = make_wp(obstacles=[(1, 1)])
        path = make_path((0, 0), (1, 0), (2, 0), (2, 1), (2, 2))
        result = wp.simplify_path(path)
        self.assertValidSimplification(wp, path, result)
        self.assertEqual(coords(result), [(0, 0), (2, 0), (2, 2)])

    def test_around_a_wall(self):
        # Wall of trees at x=3, y=0..2; must go under it via y=3
        wp = make_wp(obstacles=[(3, 0), (3, 1), (3, 2)])
        path = wp.find_path(P(0, 0), P(6, 0))
        self.assertIsNotNone(path)
        result = wp.simplify_path(path)
        self.assertValidSimplification(wp, path, result)
        self.assertLess(len(result), len(path))

    def test_never_more_nodes_than_no_diagonal_mode(self):
        wp = make_wp(obstacles=[(2, 1), (4, 2)])
        path = make_path((0, 0), (1, 0), (1, 1), (1, 2), (2, 2), (3, 2), (3, 3), (4, 3), (5, 3))
        with_diag = wp.simplify_path(path, True)
        without = wp.simplify_path(path, False)
        self.assertValidSimplification(wp, path, with_diag)
        self.assertLessEqual(len(with_diag), len(without))


class TestWithFindPathAndUpdate(unittest.TestCase):

    def test_update_marks_trees_and_simplify_avoids_them(self):
        wp = Waypoint()
        # Tree around world coords (850, 850) -> cell (1, 1)
        # update() takes the whole game_state (robots + objects)
        from config import ROBOT_ID
        wp.update({
            "robots": {ROBOT_ID: {"position": {"x": 300, "y": 300}, "dir": 0}},
            "objects": {
                "construction_material": {},
                "trees": {"t1": {"id": "t1", "type": "cherry", "position": {"x": 850, "y": 850}}},
            },
        })
        self.assertEqual(wp.board[1][1], -2)
        path = make_path((0, 0), (1, 0), (2, 0), (2, 1), (2, 2))
        result = wp.simplify_path(path)
        self.assertNotIn((1, 1), coords(result))
        for a, b in zip(result, result[1:]):
            self.assertTrue(wp.line_of_sight(a, b))

    def test_find_path_avoids_trees(self):
        # You said -1/-2 are obstacles. find_path currently only blocks == 1,
        # so it may route straight through trees. This test checks for that.
        wp = make_wp(obstacles=[(1, 0), (1, 1), (1, 2)])
        path = wp.find_path(P(0, 0), P(2, 0))
        self.assertIsNotNone(path)
        for c in coords(path):
            self.assertNotIn(c, [(1, 0), (1, 1), (1, 2)], "find_path went through a tree")


class TestBlockOnTree(unittest.TestCase):

    def state(self, blocks, trees):
        from config import ROBOT_ID
        def obj(kind, items):
            return {i: {"id": i, "type": t, "position": {"x": x, "y": y}} for i, (t, x, y) in items.items()}
        return {
            "robots": {ROBOT_ID: {"position": {"x": 300, "y": 300}, "dir": 0}},
            "objects": {"construction_material": obj("m", blocks), "trees": obj("t", trees)},
        }

    def test_block_on_tree_is_still_a_target(self):
        wp = Waypoint()
        # wood and tree both in cell (2, 1)
        wp.update(self.state({"b": ("wood", 1300, 800)}, {"t": ("apple", 1300, 800)}))
        self.assertEqual(wp.board[1][2], -1)          # cell stays an obstacle
        wp.find_next(wp.coord_to_map(wp.curr_robot))
        self.assertEqual(wp.next_block["id"], "b")
        self.assertEqual(coords(wp.curr_path)[-1], (2, 1))
        self.assertEqual(coords(wp.next_path)[0], (2, 1))

    def test_only_the_target_cell_is_enterable(self):
        wp = Waypoint()
        wp.update(self.state({"b": ("wood", 1300, 800)}, {"t": ("apple", 1300, 800)}))
        wp.find_next(wp.coord_to_map(wp.curr_robot))
        # The cell is only the end of the way to the block / start of the way to the base
        self.assertNotIn((2, 1), coords(wp.curr_path)[:-1])
        self.assertNotIn((2, 1), coords(wp.next_path)[1:])
        # A route to anything else must go around it, even after a replan cleared nothing
        wp._passable = set()
        self.assertNotIn((2, 1), coords(wp.find_path(P(0, 1), P(4, 1))))

    def test_is_same_path_accepts_own_route(self):
        wp = Waypoint()
        wp.update(self.state({"b": ("wood", 1300, 800)}, {"t": ("apple", 1300, 800)}))
        wp.find_next(wp.coord_to_map(wp.curr_robot))
        self.assertTrue(wp.is_same_path())

    def test_block_without_tree_preferred_over_block_under_tree(self):
        wp = Waypoint()
        # Two wood blocks, same distance from the robot; one under a tree
        wp.update(self.state(
            {"a": ("wood", 300, 1300), "b": ("wood", 1300, 300)},
            {"t": ("apple", 1300, 300)}))
        wp.find_next(wp.coord_to_map(wp.curr_robot))
        self.assertEqual(wp.next_block["id"], "a")

    def test_steel_under_tree_beats_far_wood(self):
        wp = Waypoint()
        wp.update(self.state(
            {"s": ("steel", 1300, 300), "w": ("wood", 2300, 300)},
            {"t": ("apple", 1300, 300)}))
        wp.find_next(wp.coord_to_map(wp.curr_robot))
        self.assertEqual(wp.next_block["id"], "s")      # 4 - 1 = 3 points

    def test_wood_under_cherry_is_skipped(self):
        wp = Waypoint()
        wp.update(self.state(
            {"w": ("wood", 1300, 300), "x": ("wood", 2800, 1800)},
            {"t": ("cherry", 1300, 300)}))               # 2 - 2 = 0 points
        wp.find_next(wp.coord_to_map(wp.curr_robot))
        self.assertEqual(wp.next_block["id"], "x")


if __name__ == "__main__":
    unittest.main(verbosity=2)
