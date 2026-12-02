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
        wp = Waypoint(role="builder")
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
        wp.curr_robot = P(2300, 800)        # drove there and grabbed it
        to_base = wp.get_path()
        self.assertEqual(wp.next_block["id"], "near")
        self.assertEqual(coords(to_block)[0], (0, 0))
        self.assertEqual(coords(to_block)[-1], (4, 1))
        self.assertEqual(coords(to_base)[0], (4, 1))
        self.assertIn(coords(to_base)[-1], [(6, 1), (6, 2)])
        self.assertNotIn((2, 0), coords(to_block))


class TestDetour(unittest.TestCase):

    def board(self, blocks=(), trees=()):
        """blocks/trees: (id, x, y) in world coords."""
        from config import ROBOT_ID
        wp = Waypoint(role="builder")
        wp.update({"robots": {ROBOT_ID: {"position": {"x": 300, "y": 300}, "dir": 0}},
                   "objects": {
                       "construction_material": {i: {"id": i, "type": "wood", "position": {"x": x, "y": y}}
                                                 for i, x, y in blocks},
                       "trees": {i: {"id": i, "type": "tree", "position": {"x": x, "y": y}}
                                 for i, x, y in trees}}})
        return wp

    def min_clearance(self, path, bx, by):
        from math import hypot
        best = float("inf")
        for a, b in zip(path, path[1:]):
            for i in range(101):
                x = a.x + (b.x - a.x) * i / 100
                y = a.y + (b.y - a.y) * i / 100
                best = min(best, hypot(x - bx, y - by))
        return best

    def test_clear_leg_is_unchanged(self):
        wp = self.board(blocks=[("b", 1800, 1300)])
        path = [P(300, 300), P(3300, 300)]
        self.assertEqual(coords(wp.detour(path)), coords(path))

    def test_sidesteps_block_on_the_leg(self):
        from config import BLOCK_CLEARANCE
        wp = self.board(blocks=[("b", 1800, 330)])
        path = wp.detour([P(300, 300), P(3300, 300)])
        self.assertEqual(len(path), 4)                       # two points beside it
        self.assertGreaterEqual(self.min_clearance(path, 1800, 330), BLOCK_CLEARANCE - 2)
        self.assertLess(max(p.y for p in path[1:-1]), 300)    # passes on the near side
        self.assertGreater(min(p.y for p in path), 300 - 2 * BLOCK_CLEARANCE)  # small detour

    def test_ignores_target_and_end_cells(self):
        wp = self.board(blocks=[("target", 1800, 300), ("in_goal_cell", 3200, 300)])
        path = [P(300, 300), P(3300, 300)]
        self.assertEqual(len(wp.detour(path, skip_ids=("target",))), 2)

    def test_other_side_when_a_tree_is_in_the_way(self):
        # Leg along y=700 (row 1, TREE_CLEARANCE off row 0), block just past it;
        # the near side would dip into row 0, which is all trees -> go the other way
        wp = self.board(blocks=[("b", 1800, 730)],
                        trees=[("t%d" % x, 300 + 500 * x, 300) for x in range(7)])
        path = wp.detour([P(300, 700), P(3300, 700)])
        self.assertEqual(len(path), 4)
        self.assertGreater(min(p.y for p in path[1:-1]), 700)

    def test_sidestep_keeps_tree_clearance(self):
        # Near side (y=620) passes 70 mm from tree cell (3,0): take the other side
        wp = self.board(blocks=[("b", 1800, 820)], trees=[("t", 1800, 300)])
        path = wp.detour([P(300, 800), P(3300, 800)])
        self.assertGreater(min(p.y for p in path[1:-1]), 800)

    def test_two_blocks_in_a_row(self):
        from config import BLOCK_CLEARANCE
        wp = self.board(blocks=[("a", 1300, 1300), ("b", 2300, 1290)])
        path = wp.detour([P(300, 1300), P(3300, 1300)])
        for bx, by in ((1300, 1300), (2300, 1290)):
            self.assertGreaterEqual(self.min_clearance(path, bx, by), BLOCK_CLEARANCE - 2)

    def test_no_room_drives_through(self):
        # Block hugging the board edge with trees on the other side: keep the leg
        wp = self.board(blocks=[("b", 1800, 100)],
                        trees=[("t%d" % x, 300 + 500 * x, 800) for x in range(7)])
        self.assertEqual(len(wp.detour([P(300, 300), P(3300, 300)])), 2)


class TestOffGrid(unittest.TestCase):

    def test_robot_off_the_grid_still_gets_a_path(self):
        # Followed a block over the bottom edge of the 7x4 grid (y > 2050)
        from config import ROBOT_ID
        wp = Waypoint(role="builder")
        wp.update({"robots": {ROBOT_ID: {"position": {"x": 1800, "y": 2300}, "dir": 0}},
                   "objects": {"construction_material": {
                       "b": {"id": "b", "type": "wood", "position": {"x": 1300, "y": 800}}},
                       "trees": {}}})
        path = wp.get_path()
        self.assertEqual(coords(path)[0], (3, 3))      # nearest cell on the grid
        self.assertEqual(coords(path)[-1], (2, 1))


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


class TestTreeClearance(unittest.TestCase):

    def test_route_leg_does_not_graze_a_tree_corner(self):
        # (0,0)->(3,2) never enters cell (3,1) but passes 69 mm from its
        # corner: the robot's side would scrape into the tree cell
        wp = make_wp(obstacles=[(3, 1)])
        self.assertFalse(wp.line_of_sight(P(0, 0), P(3, 2)))
        self.assertTrue(wp.line_of_sight(P(0, 0), P(6, 0)))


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

    def test_closest_tree_not_cherry_first(self):
        # Cherry in the far supply cell: take the normal tree next to us
        wp = self.plan(bricks=[("b1", "wood", 3, 0)], robot=(1, 0),
                       trees=self.supply(("normal", "tree")) +
                             self.supply(("cherry", "cherry"), cell=(0, 2)))
        self.assertEqual(wp.next_block["id"], "normal")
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

    def test_fallback_plants_next_to_own_base(self):
        # All brick cells planted -> plant right next to the naturalist base
        wp = self.plan(bricks=[("planted", "wood", 2, 1)],
                       trees=self.supply(("a", "tree")), board_trees=[(2, 1)])
        target = (wp.next_target.x, wp.next_target.y)
        self.assertIn(target, [(1, 1), (1, 2), (0, 0), (0, 3)])

    def test_fallback_keeps_an_exit_from_own_base(self):
        # Three of the four cells around our base are planted: the fourth
        # would wall in the supply (and us), so plant further out instead
        wp = self.plan(trees=self.supply(("a", "tree")), robot=(1, 3),
                       board_trees=[(1, 1), (1, 2), (0, 0)])
        target = (wp.next_target.x, wp.next_target.y)
        self.assertNotEqual(target, (0, 3))
        self.assertNotIn(target, [(6, 1), (6, 2)])

    def test_bricks_before_fallback(self):
        wp = self.plan(bricks=[("b", "wood", 1, 3)], trees=self.supply(("a", "tree")))
        self.assertEqual((wp.next_target.x, wp.next_target.y), (1, 3))

    def test_does_not_lock_itself_out_of_supply(self):
        # (1,1),(1,2),(0,3) are trees; planting in (0,0) would wall in the supply
        wp = self.plan(bricks=[("trap", "wood", 0, 0), ("ok", "wood", 3, 3)],
                       trees=self.supply(("a", "tree")), robot=(0, 1),
                       board_trees=[(1, 1), (1, 2), (0, 3)])
        self.assertEqual((wp.next_target.x, wp.next_target.y), (3, 3))

    def test_full_game_plants_near_own_base_and_keeps_it_open(self):
        # Plant tree after tree: bricks first, then cells near our base
        supply = self.supply(*[("c%d" % i, "cherry") for i in range(3)]) + \
                 self.supply(*[("n%d" % i, "tree") for i in range(7)], cell=(0, 2))
        bricks = [(i, "wood") + centre(x, y)
                  for i, x, y in (("b1", 2, 1), ("b2", 4, 3), ("b3", 3, 0), ("b4", 5, 3))]
        planted, robot, targets = [], (0, 1), []
        for _ in range(10):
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
        # Then cells close to our own base (not the builder's). Not strictly
        # closest first: a cell that would cut off a pocket waits until the
        # pocket itself is planted.
        dist = lambda c: min(abs(c[0] - 0) + abs(c[1] - b) for b in (1, 2))
        fallback = targets[4:]
        self.assertEqual(dist(fallback[0]), 1)
        self.assertTrue(all(c[0] <= 2 for c in fallback), fallback)
        # Our base still has a way out
        wp = Waypoint(role="naturalist")
        wp.update(game_state(bricks=bricks, trees=planted, robot=centre(*robot)))
        self.assertTrue(wp._reachable_from_supply() - {(0, 1), (0, 2)})

    def test_planted_cell_not_picked_again_before_server_sees_tree(self):
        # The board was last updated while we still held the cherry, so the
        # brick cell still looks free. It must not be picked a second time.
        wp = Waypoint(role="naturalist")
        wp.carrying_id = "cherry"
        wp.update(game_state(
            bricks=[("b1", "wood") + centre(2, 1), ("b2", "wood") + centre(4, 3)],
            trees=self.supply(("normal", "tree")) + [("cherry", "cherry") + centre(1, 1)],
            robot=centre(1, 1),
        ))
        wp.find_next(P(1, 1))
        first = (wp.next_target.x, wp.next_target.y)
        wp.mark_planted(wp.next_target)
        wp.carrying_id = None
        wp.curr_path = wp.next_path = None
        wp.find_next(P(1, 1))           # same (stale) board
        self.assertNotEqual((wp.next_target.x, wp.next_target.y), first)

    def test_empty_supply_means_nothing_to_do(self):
        wp = self.plan(bricks=[("b", "wood", 3, 1)])
        self.assertIsNone(wp.get_path())

    def test_carried_tree_is_not_an_obstacle(self):
        wp = Waypoint(role="naturalist")
        wp.carrying_id = "held"
        wp.update(game_state(trees=[("held", "tree") + centre(3, 2)]))
        self.assertEqual(wp.board[2][3], 0)


class TestAttackPickup(unittest.TestCase):

    def wp(self, bricks=(), trees=(), robot=(3, 3)):
        """bricks: (id, x, y) cells, trees: (id, type, x, y) cells."""
        wp = Waypoint(role="naturalist")
        wp.update(game_state(
            bricks=[(i, "wood") + centre(x, y) for i, x, y in bricks],
            trees=[(i, t) + centre(x, y) for i, t, x, y in trees],
            robot=centre(*robot)))
        return wp

    def test_cherry_not_guarding_a_brick_first(self):
        wp = self.wp(bricks=[("b", 3, 2)],
                     trees=[("guard", "cherry", 3, 2), ("near", "tree", 4, 3), ("far", "cherry", 1, 0)])
        self.assertTrue(wp.plan_attack_pickup(P(3, 3)))
        self.assertEqual(wp.next_block["id"], "far")
        self.assertEqual(coords(wp.curr_path)[-1], (1, 0))
        self.assertIsNone(wp.next_path)

    def test_no_free_tree(self):
        wp = self.wp(bricks=[("b", 3, 2)], trees=[("guard", "tree", 3, 2)])
        self.assertFalse(wp.plan_attack_pickup(P(3, 3)))


class TestNaturalistRelocate(unittest.TestCase):

    def wp(self, bricks=(), trees=(), robot=(3, 3)):
        """bricks/trees: (id, x, y) cells; supply trees go in cell (0, 1)."""
        wp = Waypoint(role="naturalist")
        wp.update(game_state(
            bricks=[(i, "wood") + centre(x, y) for i, x, y in bricks],
            trees=[(i, "tree") + centre(x, y) for i, x, y in trees],
            robot=centre(*robot)))
        return wp

    def test_moves_tree_from_empty_cell_onto_free_brick(self):
        wp = self.wp(bricks=[("b", 4, 1)], trees=[("lonely", 2, 3)])
        self.assertTrue(wp.has_work())
        wp.find_next(P(3, 3))
        self.assertEqual(wp.next_block["id"], "lonely")
        self.assertEqual(coords(wp.curr_path)[-1], (2, 3))    # drive to the tree
        self.assertEqual((wp.next_target.x, wp.next_target.y), (4, 1))

    def test_tree_on_a_brick_stays(self):
        wp = self.wp(bricks=[("b", 4, 1), ("c", 2, 2)], trees=[("good", 2, 2)])
        self.assertEqual(wp.misplaced_trees(), [])
        self.assertFalse(wp.has_work())     # nothing to move -> attack
        self.assertIsNone(wp.get_path())

    def test_second_tree_on_a_brick_moves_to_free_brick(self):
        wp = self.wp(bricks=[("b", 4, 1), ("c", 2, 2)], trees=[("t1", 2, 2), ("t2", 2, 2)])
        self.assertEqual(wp.misplaced_trees(), [("t2", P(2, 2))])     # one stays
        self.assertTrue(wp.has_work())
        wp.find_next(P(3, 3))
        self.assertEqual(wp.next_block["id"], "t2")
        self.assertEqual((wp.next_target.x, wp.next_target.y), (4, 1))

    def test_double_tree_without_free_brick_stays(self):
        wp = self.wp(bricks=[("c", 2, 2)], trees=[("t1", 2, 2), ("t2", 2, 2)])
        self.assertFalse(wp.has_work())

    def test_no_free_brick_means_no_move(self):
        wp = self.wp(bricks=[("b", 4, 1)], trees=[("on_b", 4, 1), ("lonely", 2, 3)])
        self.assertFalse(wp.has_work())

    def test_supply_first(self):
        wp = self.wp(bricks=[("b", 4, 1)], trees=[("lonely", 2, 3), ("s", 0, 1)])
        wp.find_next(P(3, 3))
        self.assertEqual(wp.next_block["id"], "s")

    def test_moving_brick_is_not_a_target(self):
        wp = self.wp(bricks=[("b", 4, 1)], trees=[("lonely", 2, 3)])
        # Enemy drags the brick 200 mm within the same cell
        x, y = centre(4, 1)
        wp.update(game_state(bricks=[("b", "wood", x + 200, y)],
                             trees=[("lonely", "tree") + centre(2, 3)], robot=centre(3, 3)))
        self.assertIn(P(4, 1), wp.moving_cells)
        self.assertFalse(wp.has_work())
        self.assertIsNone(wp.get_path())

    def test_small_jitter_is_not_motion(self):
        wp = self.wp(bricks=[("b", 4, 1)])
        x, y = centre(4, 1)
        wp.update(game_state(bricks=[("b", "wood", x + 20, y - 15)], robot=centre(3, 3)))
        self.assertEqual(wp.moving_cells, set())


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

    def test_builder_close_brick_under_tree_beats_far_free_brick(self):
        # Under the tree: 1 point for ~4 cells. Free: 2 points for ~11 cells.
        wp = Waypoint(role="builder")
        wp.update(game_state(bricks=[("under_tree", "wood") + centre(4, 1),
                                     ("free", "wood") + centre(0, 3)],
                             trees=[("t", "tree") + centre(4, 1)],
                             robot=centre(3, 1)))
        wp.find_next(P(3, 1))
        self.assertEqual(wp.next_block["id"], "under_tree")

    def test_builder_free_brick_beats_brick_under_tree_at_similar_distance(self):
        # Both about as far: the free one is worth twice as much
        wp = Waypoint(role="builder")
        wp.update(game_state(bricks=[("under_tree", "wood") + centre(4, 1),
                                     ("free", "wood") + centre(4, 2)],
                             trees=[("t", "tree") + centre(4, 1)],
                             robot=centre(3, 1)))
        wp.find_next(P(3, 1))
        self.assertEqual(wp.next_block["id"], "free")

    def test_builder_takes_brick_under_tree_when_no_free_brick_left(self):
        wp = Waypoint(role="builder")
        wp.update(game_state(bricks=[("under_tree", "wood") + centre(4, 1)],
                             trees=[("t", "tree") + centre(4, 1)],
                             robot=centre(3, 1)))
        wp.find_next(P(3, 1))
        self.assertIsNotNone(wp.next_block)
        self.assertEqual(wp.next_block["id"], "under_tree")

    def test_brick_points(self):
        wp = Waypoint(role="builder")
        wp.update(game_state(bricks=[("w", "wood") + centre(1, 1),
                                     ("s", "steel") + centre(2, 2),
                                     ("wt", "wood") + centre(3, 3),
                                     ("wc", "wood") + centre(4, 1)],
                             trees=[("t", "tree") + centre(3, 3),
                                    ("c", "cherry") + centre(4, 1)]))
        bricks = wp.curr["construction_material"]
        self.assertEqual(wp.brick_points(bricks["w"]), 2)
        self.assertEqual(wp.brick_points(bricks["s"]), 4)
        self.assertEqual(wp.brick_points(bricks["wt"]), 1)
        self.assertEqual(wp.brick_points(bricks["wc"]), 0)     # cherry: not worth it
        self.assertNotIn("wc", [p[0] for p in wp._builder_pickups()])

    def test_robot_in_tree_cell_still_reaches_brick_under_tree(self):
        # Robot just took a brick from under a tree; next brick is under a tree too
        wp = Waypoint(role="builder")
        wp.update(game_state(bricks=[("b", "steel") + centre(1, 1)],
                             trees=[("t1", "tree") + centre(3, 0),
                                    ("t2", "tree") + centre(1, 1)],
                             robot=centre(3, 0)))
        to_block = wp.get_path()
        self.assertEqual(coords(to_block)[0], (3, 0))
        self.assertEqual(coords(to_block)[-1], (1, 1))
        self.assertEqual(coords(wp.get_path())[-1][0], 6)     # then on to the base

    def test_clear_path_skips_waypoints_only_when_safe(self):
        wp = make_wp(obstacles=[(2, 1)])        # tree cell spans x 1050..1550, y 550..1050
        # Straight along row 0, well clear of the tree cell
        self.assertTrue(wp.clear_path(P(*centre(0, 0)), P(*centre(4, 0)), []))
        # Through the tree cell, and grazing it closer than TREE_CLEARANCE
        self.assertFalse(wp.clear_path(P(*centre(0, 1)), P(*centre(4, 1)), []))
        self.assertFalse(wp.clear_path(P(300, 500), P(2300, 500), []))
        # A block on the line (and not skipped) also stops the shortcut
        self.assertFalse(wp.clear_path(P(*centre(0, 0)), P(*centre(4, 0)), [P(1300, 320)]))
        self.assertTrue(wp.clear_path(P(*centre(0, 0)), P(*centre(4, 0)), [P(1300, 600)]))

    def test_brick_off_the_grid_does_not_crash_planning(self):
        # A brick pushed past the last row (cell y = 4) used to raise IndexError
        wp = Waypoint(role="builder")
        wp.update(game_state(bricks=[("off", "wood", 1300, 2400),
                                     ("on", "wood") + centre(2, 1)],
                             robot=centre(0, 0)))
        self.assertEqual(coords(wp.get_path())[-1], (2, 1))

    def test_leg_home_is_planned_from_where_the_robot_grabbed(self):
        # Block in (4,2): from its cell base (6,2) is nearest. The robot grabs it
        # from (5,1), where (6,1) is nearest: go there, straight.
        wp = Waypoint(role="builder")
        wp.update(game_state(bricks=[("b", "wood") + centre(4, 2)], robot=centre(0, 2)))
        self.assertEqual(coords(wp.get_path())[-1], (4, 2))
        wp.curr_robot = P(*centre(5, 1))
        self.assertEqual(coords(wp.get_path()), [(5, 1), (6, 1)])

    def test_wall_distance_ahead_of_block(self):
        wp = make_wp()
        # Driving right toward a block 60 mm from the right wall (x = 3550)
        self.assertAlmostEqual(wp.wall_distance(P(3000, 1000), P(3490, 1000)), 60)
        # Driving away from that wall: the left wall is far
        self.assertAlmostEqual(wp.wall_distance(P(3490, 1000), P(3000, 1000)), 2950)
        # Diagonal toward the top-left corner: the y = 50 wall comes first
        self.assertAlmostEqual(wp.wall_distance(P(400, 400), P(200, 200)), 150 * 2 ** 0.5)
        # Block pushed outside the board: 0
        self.assertEqual(wp.wall_distance(P(300, 300), P(300, 20)), 0)

    def test_near_obstacle_marks_waypoints_next_to_trees(self):
        wp = make_wp(obstacles=[(2, 1)])
        self.assertTrue(wp.near_obstacle(P(*centre(3, 2))))    # diagonal neighbour
        self.assertTrue(wp.near_obstacle(P(*centre(2, 0))))    # straight neighbour
        self.assertFalse(wp.near_obstacle(P(*centre(4, 3))))   # two cells away
        self.assertFalse(wp.near_obstacle(P(*centre(2, 1))))   # the tree cell itself


def with_enemy(state, x, y):
    """Add the enemy robot at world (x, y) to a game_state."""
    state["robots"]["enemy"] = {"position": {"x": x, "y": y}, "dir": 0}
    return state


class TestEnemyAvoidance(unittest.TestCase):

    def test_enemy_cells(self):
        wp = Waypoint(role="builder")
        wp.update(with_enemy(game_state(), *centre(3, 1)))
        self.assertEqual(wp.enemy_cells(), {(3, 1)})
        # Right on the border between (3,1) and (4,1): both cells
        wp.update(with_enemy(game_state(), 2050, 800))
        self.assertEqual(wp.enemy_cells(), {(3, 1), (4, 1)})
        wp.update(game_state())
        self.assertEqual(wp.enemy_cells(), set())

    def test_route_goes_around_enemy(self):
        wp = Waypoint(role="builder")
        wp.update(with_enemy(game_state(bricks=[("b", "wood") + centre(4, 0)], robot=centre(0, 0)),
                             *centre(2, 0)))
        path = wp.get_path()
        self.assertIsNotNone(path)
        for a, b in zip(path, path[1:]):
            self.assertTrue(wp.line_of_sight(a, b))
        # The enemy's cell is not on the route, and no leg crosses it
        wp.board[0][2] = -4
        for a, b in zip(path, path[1:]):
            self.assertTrue(wp.line_of_sight(a, b), "leg %s -> %s crosses the enemy" % (a, b))
        self.assertEqual(wp.board[0][2], -4)

    def test_board_is_restored_after_planning(self):
        wp = Waypoint(role="builder")
        wp.update(with_enemy(game_state(bricks=[("b", "wood") + centre(4, 0)], robot=centre(0, 0)),
                             *centre(2, 0)))
        wp.get_path()
        self.assertNotIn(-4, [v for row in wp.board for v in row])

    def test_plans_anyway_when_enemy_stands_on_the_only_brick(self):
        wp = Waypoint(role="builder")
        wp.update(with_enemy(game_state(bricks=[("b", "wood") + centre(3, 2)], robot=centre(0, 0)),
                             *centre(3, 2)))
        self.assertIsNotNone(wp.get_path())
        self.assertEqual(wp.next_block["id"], "b")

    def test_enemy_cell_is_no_tree_penalty(self):
        wp = Waypoint(role="builder")
        wp.update(with_enemy(game_state(bricks=[("b", "wood") + centre(3, 2)]), *centre(3, 2)))
        saved = wp._block_enemy(P(0, 0))
        try:
            self.assertEqual(wp.brick_points(wp.curr["construction_material"]["b"]), 2)
        finally:
            wp._unblock(saved)

    def test_reroute_around_enemy_keeps_the_trip(self):
        # Going for a brick at (4,0) along row 0; the enemy steps in at (2,0)
        wp = Waypoint(role="builder")
        wp.update(game_state(bricks=[("b", "wood") + centre(4, 0)], robot=centre(0, 0)))
        wp.get_path()
        home_leg = wp.curr_path
        wp.update(with_enemy(game_state(bricks=[("b", "wood") + centre(4, 0)], robot=centre(1, 0)),
                             *centre(2, 0)))
        self.assertTrue(wp.reroute(carrying=False))
        self.assertEqual(coords(wp.curr_path)[0], (1, 0))
        self.assertEqual(coords(wp.curr_path)[-1], (4, 0))
        self.assertNotIn((2, 0), coords(wp.curr_path))
        self.assertIs(wp.next_path, home_leg)       # the leg home is kept
        self.assertEqual(wp.next_block["id"], "b")

    def test_no_reroute_when_enemy_stands_on_the_goal(self):
        wp = Waypoint(role="builder")
        wp.update(game_state(bricks=[("b", "wood") + centre(4, 0)], robot=centre(0, 0)))
        wp.get_path()
        wp.update(with_enemy(game_state(bricks=[("b", "wood") + centre(4, 0)], robot=centre(1, 0)),
                             *centre(4, 0)))
        self.assertFalse(wp.reroute(carrying=False))

    def test_naturalist_reroute_to_planting_cell(self):
        wp = Waypoint(role="naturalist")
        wp.next_target = P(4, 1)
        wp.update(with_enemy(game_state(robot=centre(1, 1)), *centre(2, 1)))
        self.assertTrue(wp.reroute(carrying=True))
        self.assertEqual(coords(wp.curr_path)[-1], (4, 1))
        self.assertNotIn((2, 1), coords(wp.curr_path))
        self.assertIsNone(wp.next_path)


class TestNaturalistPlacing(unittest.TestCase):

    def cell_box(self, x, y):
        return 50 + 500 * x, 50 + 500 * y, 550 + 500 * x, 550 + 500 * y

    def test_drop_point_beside_brick_on_approach_side(self):
        wp = Waypoint(role="naturalist")
        wp.update(game_state(bricks=[("b", "wood") + centre(3, 1)]))
        approach = P(*centre(1, 1))                 # coming from the left
        drop = wp.drop_point(P(3, 1), approach)
        bx, by = centre(3, 1)
        self.assertGreaterEqual(((drop.x - bx) ** 2 + (drop.y - by) ** 2) ** 0.5, 200)
        x0, y0, x1, y1 = self.cell_box(3, 1)
        self.assertTrue(x0 + 100 <= drop.x <= x1 - 100 and y0 + 100 <= drop.y <= y1 - 100)
        self.assertLess(drop.x, bx)                 # on our side of the brick, not behind it

    def test_drop_point_without_bricks_is_nearest_inside_point(self):
        wp = Waypoint(role="naturalist")
        wp.update(game_state())
        drop = wp.drop_point(P(3, 1), P(*centre(1, 1)))
        x0, y0, x1, y1 = self.cell_box(3, 1)
        self.assertEqual(drop.x, x0 + 100)          # closest edge, kept inside

    def test_drop_point_crowded_cell_takes_most_room(self):
        wp = Waypoint(role="naturalist")
        x0, y0, x1, y1 = self.cell_box(3, 1)
        bricks = [("b%d" % i, "wood", x, y) for i, (x, y) in enumerate(
            [(x0 + 150, y0 + 150), (x1 - 150, y0 + 150), (x0 + 150, y1 - 150),
             (x1 - 150, y1 - 150), ((x0 + x1) / 2, (y0 + y1) / 2)])]
        wp.update(game_state(bricks=bricks))
        drop = wp.drop_point(P(3, 1), P(*centre(1, 1)))
        self.assertTrue(x0 + 100 <= drop.x <= x1 - 100 and y0 + 100 <= drop.y <= y1 - 100)
        nearest = min(((drop.x - b[2]) ** 2 + (drop.y - b[3]) ** 2) ** 0.5 for b in bricks)
        self.assertGreater(nearest, 100)

    def test_planting_path_avoids_bricks_in_target_cell(self):
        wp = Waypoint(role="naturalist")
        wp.update(game_state(bricks=[("b", "wood") + centre(3, 1)]))
        pts = [P(*centre(1, 1)), P(*centre(3, 1))]
        self.assertEqual(wp.avoid_blocks(pts), [])                  # default: end cell ignored
        self.assertEqual(len(wp.avoid_blocks(pts, ignore_end=False)), 1)

    def test_nearest_supply_tree(self):
        wp = Waypoint(role="naturalist")
        wp.update(game_state(trees=[("far", "tree", 120, 650), ("near", "tree", 420, 900)]))
        self.assertEqual(wp.nearest_supply_tree(P(900, 900))[0], "near")
        self.assertEqual(wp.nearest_supply_tree(P(100, 640))[0], "far")
        wp.update(game_state())
        self.assertIsNone(wp.nearest_supply_tree(P(900, 900)))


if __name__ == "__main__":
    unittest.main(verbosity=2)
