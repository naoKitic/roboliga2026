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


def game_state(bricks=(), trees=(), robot=(300, 300)):
    """bricks: (id, type, x, y), trees: (id, type, x, y) in world coords."""
    from config import ROBOT_ID
    return {
        "robots": {ROBOT_ID: {"position": {"x": robot[0], "y": robot[1]}, "dir": 0}},
        "objects": {
            "construction_material": {
                i: {"id": i, "type": t, "position": {"x": x, "y": y}} for i, t, x, y in bricks
            },
            "trees": {
                i: {"id": i, "type": t, "position": {"x": x, "y": y}} for i, t, x, y in trees
            },
        },
    }


def centre(x, y):
    """World coords of the centre of cell (x, y)."""
    return 300 + 500 * x, 300 + 500 * y


class TestNaturalist(unittest.TestCase):

    def plan(self, bricks=(), trees=(), robot=(0, 0), board_trees=()):
        wp = Waypoint(role="naturalist")
        objs_trees = list(trees) + [
            ("p%d" % n, "tree") + centre(x, y) for n, (x, y) in enumerate(board_trees)
        ]
        wp.update(game_state(
            bricks=[(i, t) + centre(x, y) for i, t, x, y in bricks],
            trees=objs_trees,     # already in world coords
            robot=centre(*robot),
        ))
        wp.find_next(P(*robot))
        return wp

    def supply(self, *ids_types, cell=(0, 1)):
        return [(i, t) + centre(*cell) for i, t in ids_types]

    def test_supply_trees_are_not_obstacles(self):
        wp = Waypoint(role="naturalist")
        wp.update(game_state(trees=self.supply(("a", "tree"), ("b", "cherry"))))
        self.assertEqual(wp.board[1][0], 0)
        self.assertEqual(set(wp.supply), {"a", "b"})

    def test_cherry_before_normal_tree(self):
        wp = self.plan(bricks=[("b1", "wood", 3, 1)],
                       trees=self.supply(("normal", "tree")) +
                             self.supply(("cherry", "cherry"), cell=(0, 2)))
        self.assertEqual(wp.next_block["id"], "cherry")
        self.assertEqual(wp.next_block["key"], "trees")

    def test_picks_closest_brick_cell(self):
        wp = self.plan(bricks=[("far", "wood", 5, 1), ("near", "wood", 2, 1)],
                       trees=self.supply(("a", "tree")))
        self.assertEqual((wp.next_target.x, wp.next_target.y), (2, 1))
        self.assertEqual(coords(wp.next_path)[-1], (2, 1))

    def test_never_plants_in_builder_base(self):
        wp = self.plan(bricks=[("inbase", "wood", 6, 1), ("ok", "wood", 4, 3)],
                       trees=self.supply(("a", "tree")))
        self.assertEqual((wp.next_target.x, wp.next_target.y), (4, 3))

    def test_skips_brick_cell_with_tree(self):
        wp = self.plan(bricks=[("planted", "wood", 2, 1), ("free", "wood", 5, 3)],
                       trees=self.supply(("a", "tree")), board_trees=[(2, 1)])
        self.assertEqual((wp.next_target.x, wp.next_target.y), (5, 3))

    def test_fallback_walls_in_builder_base(self):
        # All brick cells planted -> plant right next to the builder base
        wp = self.plan(bricks=[("planted", "wood", 2, 1)],
                       trees=self.supply(("a", "tree")), board_trees=[(2, 1)])
        target = (wp.next_target.x, wp.next_target.y)
        self.assertIn(target, [(5, 1), (5, 2), (6, 0), (6, 3)])

    def test_fallback_fills_last_gap_to_builder_base(self):
        wp = self.plan(trees=self.supply(("a", "tree")),
                       board_trees=[(5, 1), (5, 2), (6, 0)])
        self.assertEqual((wp.next_target.x, wp.next_target.y), (6, 3))

    def test_bricks_before_fallback(self):
        wp = self.plan(bricks=[("b", "wood", 1, 3)], trees=self.supply(("a", "tree")))
        self.assertEqual((wp.next_target.x, wp.next_target.y), (1, 3))

    def test_does_not_lock_itself_out_of_supply(self):
        # (1,1),(1,2),(0,3) are trees; planting in (0,0) would wall in the supply
        wp = self.plan(bricks=[("trap", "wood", 0, 0), ("ok", "wood", 3, 3)],
                       trees=self.supply(("a", "tree")), robot=(0, 1),
                       board_trees=[(1, 1), (1, 2), (0, 3)])
        self.assertEqual((wp.next_target.x, wp.next_target.y), (3, 3))

    def test_full_game_walls_in_builder_base(self):
        # Plant tree after tree: bricks first, then the builder base gets sealed
        supply = self.supply(*[("c%d" % i, "cherry") for i in range(3)]) + \
                 self.supply(*[("n%d" % i, "tree") for i in range(5)], cell=(0, 2))
        bricks = [(i, "wood") + centre(x, y)
                  for i, x, y in (("b1", 2, 1), ("b2", 4, 3), ("b3", 3, 0), ("b4", 5, 3))]
        planted, robot, targets = [], (0, 1), []
        for _ in range(8):
            wp = Waypoint(role="naturalist")
            wp.update(game_state(bricks=bricks, trees=supply + planted, robot=centre(*robot)))
            wp.find_next(P(*robot))
            self.assertIsNotNone(wp.next_block)
            t = (wp.next_target.x, wp.next_target.y)
            targets.append(t)
            for leg in (wp.curr_path, wp.next_path):
                self.assertNotIn((6, 1), coords(leg))   # never through the builder base
                self.assertNotIn((6, 2), coords(leg))
            supply = [s for s in supply if s[0] != wp.next_block["id"]]
            planted.append(("p%d" % len(planted), "tree") + centre(*t))
            robot = coords(wp.next_path)[-2]
        # The four brick cells come first
        self.assertEqual(set(targets[:4]), {(2, 1), (4, 3), (3, 0), (5, 3)})
        # Builder base can no longer be reached from the rest of the board
        wall = Waypoint(role="builder")
        for _, _, x, y in planted:
            cell = wall.coord_to_map(P(x, y))
            wall.board[cell.y][cell.x] = -1
        self.assertIsNone(wall.find_path(P(0, 0), P(6, 1)))
        self.assertIsNone(wall.find_path(P(0, 0), P(6, 2)))

    def test_empty_supply_means_nothing_to_do(self):
        wp = self.plan(bricks=[("b", "wood", 3, 1)])
        self.assertIsNone(wp.get_path())

    def test_carried_tree_is_not_an_obstacle(self):
        wp = Waypoint(role="naturalist")
        wp.carrying_id = "held"
        wp.update(game_state(trees=[("held", "tree") + centre(3, 2)]))
        self.assertEqual(wp.board[2][3], 0)


class TestBuilderUnchanged(unittest.TestCase):

    def test_builder_brings_closest_brick_to_its_base(self):
        wp = Waypoint(role="builder")
        wp.update(game_state(bricks=[("far", "wood") + centre(1, 0),
                                     ("near", "wood") + centre(4, 1)],
                             robot=centre(3, 1)))
        wp.find_next(P(3, 1))
        self.assertEqual(wp.next_block["id"], "near")
        self.assertEqual(wp.next_block["key"], "construction_material")
        self.assertIn(coords(wp.next_path)[-1], [(6, 1), (6, 2)])

    def test_builder_ignores_objects_in_its_base(self):
        wp = Waypoint(role="builder")
        wp.update(game_state(bricks=[("delivered", "wood") + centre(6, 1)]))
        self.assertNotIn("delivered", wp.curr["construction_material"])


if __name__ == "__main__":
    unittest.main(verbosity=2)
