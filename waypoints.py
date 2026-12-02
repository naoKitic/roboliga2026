#!/home/robot/roboliga/bin/python
# -*- coding: utf-8 -*-

from config import *
from util_classes import Point
from collections import deque
from math import floor, sqrt, hypot
from time import time
import heapq

class Waypoint():
    
    def __init__(self, role=None):
        # "builder" or "naturalist" (defaults to ROLE from config)
        self.role = ROLE if role is None else role
        # On init create a 2D binary table which is a graph that represents
        # the board state
        self.board = [[0 for _ in range(NUM_CELLS_WIDTH)] for _ in range(NUM_CELLS_HEIGHT)]
        self.builder_base = [Point({'x': x, 'y': y}) for x, y in BUILDER_BASE]
        self.naturalist_base = [Point({'x': x, 'y': y}) for x, y in NATURALIST_BASE]
        # Our own base: where the builder delivers / where the naturalist's tree supply is
        self.base = self.builder_base if self.role == "builder" else self.naturalist_base
        # Cells the naturalist never plants in
        self.forbidden = self.builder_base + self.naturalist_base
        self.curr = {
            'construction_material' : {},
            'trees' : {}
        }
        self.curr_robot = None

        self.curr_path = None
        self.next_path = None
        self.next_block = None      # item to pick up: {'id', 'key', 'location'}
        self.next_target = None     # naturalist: cell the tree gets planted in
        self.supply = {}            # naturalist: trees lying in our base
        self.carrying_id = None     # naturalist: id of the tree we hold
        self.brick_cells = set()    # cells with at least one brick
        self.moving_cells = set()   # cells with a brick that is being moved
        self._brick_anchor = {}     # brick id -> (x, y, time it last moved)
        # board contents -> (line_of_sight results, routes results). Planning
        # repeats the same searches many times; reset on every update()
        self._cache = {}
        # naturalist: cells we already planted in. The server only reports the
        # dropped tree after a delay, and the board was last updated while we
        # still held it, so without this the same cell gets picked again.
        self.planted = set()
        # -3: builder base, a no-go cell for the naturalist (never set for the builder)
        # -4: cell covered by the enemy robot, only while planning a route
        self.OBSTACLES = (-1, -2, -3, -4)
        self.enemy = None           # enemy robot's position (world), None if not seen

    def __str__(self):
        return "\n".join(
            "".join(str(cell).rjust(3) for cell in row) for row in self.board
        )
    
    def _is_obstacle(self, x, y):
        return self.board[y][x] in self.OBSTACLES
            
    def coord_to_map(self, coord):
        if coord.x <= 100:
            x = 0
        else:
            x = floor((coord.x - 100) / 500 + 0.1)

        if coord.y <= 100:
            y = 0
        else: 
            y = floor((coord.y - 100) / 500 + 0.1)
        
        new_point = Point({'x': x, 'y': y})   
        return new_point

    def map_to_coord(self, coord):
        x = 50 + coord.x * 500 + 250
        y = 50 + coord.y * 500 + 250
        new_point = Point({'x': x, 'y': y})
        return new_point
        
    # Pass objects part of the game_state dict
    # Loop through 
    def update(self, new):
        self._cache = {}
        self.curr = {
            'construction_material' : {},
            'trees' : {}
        }
        self.supply = {}
        self.board = [[0 for _ in range(NUM_CELLS_WIDTH)] for _ in range(NUM_CELLS_HEIGHT)]
        if self.role == "naturalist":
            # The naturalist never drives through the builder base
            for cell in self.builder_base:
                self.board[cell.y][cell.x] = -3
        self.curr_robot = Point(new['robots'][ROBOT_ID]['position'])
        self.enemy = None
        for robot_id, robot in new['robots'].items():
            if str(robot_id) != str(ROBOT_ID):
                self.enemy = Point(robot['position'])

        for key, blocks in new['objects'].items():

            for block in blocks.values():
                if key == 'construction_material':
                    if block["type"] == "steel":
                        curr_val = 2
                    else:
                        curr_val = 1
                else:
                    if block["type"] == "cherry":
                        curr_val = -2
                    else:
                        curr_val = -1

                new_coords = self.coord_to_map(Point({'x' : block["position"]["x"], 'y' : block["position"]["y"]}))

                if self.role == "naturalist":
                    if key == 'trees' and block["id"] == self.carrying_id:
                        # The tree we hold moves with us: not an obstacle
                        self.curr[key][block["id"]] = block
                        continue
                    if key == 'trees' and new_coords in self.naturalist_base:
                        # Tree supply: kept apart, not an obstacle
                        self.supply[block["id"]] = block
                        self.curr[key][block["id"]] = block
                        continue
                    # Anything in a base is ignored (and never a target)
                    if new_coords in self.forbidden:
                        continue
                # Anything in the base is ignored (and never a candidate)
                elif new_coords in self.base:
                    continue

                self.curr[key][block["id"]] = block

                if new_coords.x < 0 or new_coords.x >= NUM_CELLS_WIDTH:
                    continue
                if new_coords.y < 0 or new_coords.y >= NUM_CELLS_HEIGHT:
                    continue

                cell = self.board[new_coords.y][new_coords.x]
                if curr_val < 0:
                    if cell > 0:
                        self.board[new_coords.y][new_coords.x] = curr_val
                    elif curr_val < cell:
                        self.board[new_coords.y][new_coords.x] = curr_val
                else:
                    if cell >= 0 and curr_val > cell:
                        self.board[new_coords.y][new_coords.x] = curr_val

        self._track_bricks()

    def _track_bricks(self):
        """
        Which cells hold bricks, and which bricks are moving (e.g. the enemy
        is carrying them): a brick that shifted more than BRICK_MOVING_DIST
        counts as moving for BRICK_STILL_TIME afterwards.
        """
        now = time()
        anchors = {}
        self.brick_cells = set()
        self.moving_cells = set()
        for brick_id, brick in self.curr["construction_material"].items():
            x, y = brick["position"]["x"], brick["position"]["y"]
            cell = self._cell_of(brick)
            self.brick_cells.add(cell)
            ax, ay, moved_at = self._brick_anchor.get(brick_id, (x, y, 0))
            if hypot(x - ax, y - ay) > BRICK_MOVING_DIST:
                ax, ay, moved_at = x, y, now
            anchors[brick_id] = (ax, ay, moved_at)
            if now - moved_at < BRICK_STILL_TIME:
                self.moving_cells.add(cell)
        self._brick_anchor = anchors    # forget bricks that are gone

    def print_board(self):
        for y in range(NUM_CELLS_HEIGHT):
            line = ""
            for x in range(NUM_CELLS_WIDTH):
                line += str(self.board[y][x]).rjust(3)
            print(line)
        print()

    def is_same_path(self):
        """
        True if the planned route is still valid on the current board: the
        target block is still there and no waypoint of the queued paths
        (or a straight leg between them) has become an obstacle.
        """
        if self.next_block is not None:
            if self.next_block["id"] not in self.curr["construction_material"]:
                return False

        for path in (self.curr_path, self.next_path):
            if not path:
                continue
            for point in path:
                if self._is_obstacle(point.x, point.y):
                    return False
            for a, b in zip(path, path[1:]):
                if not self.line_of_sight(a, b):
                    return False

        return True
    
    
    def start_cell(self):
        """Our cell; off the grid (followed a block over the edge) the nearest one."""
        c = self.coord_to_map(self.curr_robot)
        return Point({'x': min(max(c.x, 0), NUM_CELLS_WIDTH - 1),
                      'y': min(max(c.y, 0), NUM_CELLS_HEIGHT - 1)})

    def get_path(self):
        start = self.start_cell()
        fresh = self.curr_path is None and self.next_path is None
        # Plan around the enemy robot; if that finds nothing (it stands on
        # the only way / on our target), plan as if it weren't there
        saved = self._block_enemy(start) if ENEMY_AVOID else {}
        try:
            self._plan_leg(start)
        finally:
            self._unblock(saved)
        if fresh and saved and self.curr_path is None:
            self._plan_leg(start)

        if self.curr_path is None:
            return None     # no route right now; caller waits and replans

        path = self.curr_path
        self.curr_path = self.next_path
        self.next_path = None

        # Already standing on the target cell: the caller expects at least a
        # start and a target, so repeat the point (arrives immediately).
        if len(path) == 1:
            path = [path[0], path[0]]
        return path

    def _plan_leg(self, start):
        """Fill curr_path (and next_path) for the next leg, as get_path needs."""
        if self.curr_path is None and self.next_path is None:
            self.find_next(start)
        elif self.next_path is None and self.role == "builder":
            # Leg home: it was planned from the pickup cell before the grab;
            # plan it again from where we really are, to the nearest base cell
            # A base cell in plain view from our exact position beats any grid
            # route (those bend at cell centres); else the shortest grid route
            carried = (self.next_block['id'],) if self.next_block else ()
            homes = []
            for b in self.base:
                end = self.map_to_coord(b)
                if self.clear_path(self.curr_robot, end, self.avoid_blocks([self.curr_robot, end], carried)):
                    homes.append((hypot(end.x - self.curr_robot.x, end.y - self.curr_robot.y), [start, b]))
            if not homes:
                r = self.routes(start)
                homes = [(r[b][0], self.path_to(r, b)) for b in self.base if self.path_to(r, b)]
            if homes:
                self.curr_path = min(homes, key=lambda h: h[0])[1]

    # ---- enemy robot avoidance -------------------------------------------

    def enemy_cells(self, keep=()):
        """
        (x, y) cells the enemy robot covers: every cell that comes within
        ENEMY_CLEARANCE of its centre (it can straddle a cell border).
        Cells in keep (our own) are left out.
        """
        if self.enemy is None:
            return set()
        ex, ey = self.enemy.x, self.enemy.y
        cells = set()
        for y in range(NUM_CELLS_HEIGHT):
            for x in range(NUM_CELLS_WIDTH):
                x0, y0 = 50 + 500 * x, 50 + 500 * y     # cell box (world)
                dx = max(x0 - ex, 0, ex - (x0 + 500))
                dy = max(y0 - ey, 0, ey - (y0 + 500))
                if hypot(dx, dy) < ENEMY_CLEARANCE and (x, y) not in keep:
                    cells.add((x, y))
        return cells

    def _block_enemy(self, start):
        """Mark the enemy's cells (not our own, not trees) as -4; returns what to restore."""
        saved = {}
        for x, y in self.enemy_cells(keep={(start.x, start.y)}):
            if not self._is_obstacle(x, y):
                saved[(x, y)] = self.board[y][x]
                self.board[y][x] = -4
        return saved

    def _unblock(self, saved):
        for (x, y), value in saved.items():
            self.board[y][x] = value

    def reroute(self, carrying):
        """
        The enemy blocks the leg we are driving: new route from our cell to
        the same goal (the pickup, or the drop-off when carrying) around the
        enemy's cells. True if one was found; get_path then returns it.
        """
        start = self.start_cell()
        if carrying:
            if self.role == "naturalist":
                goals = [self.next_target] if self.next_target else []
            else:
                goals = list(self.base)
        else:
            goals = [self.next_block['location']] if self.next_block else []
        saved = self._block_enemy(start)
        try:
            best = None
            routes = self.routes(start)
            for goal in goals:
                if not (0 <= goal.x < NUM_CELLS_WIDTH and 0 <= goal.y < NUM_CELLS_HEIGHT):
                    continue
                if self._is_obstacle(goal.x, goal.y):
                    if (goal.x, goal.y) in saved:
                        continue    # the enemy stands on the goal: nothing to route to
                    # Brick under a tree: routes can't end in it, search from it
                    back = self.routes(goal)
                    path = self.path_to(back, start)
                    path, cost = (path[::-1], back[start][0]) if path else (None, 0)
                else:
                    path = self.path_to(routes, goal)
                    cost = path and routes[goal][0]
                if path and (best is None or cost < best[0]):
                    best = (cost, path)
        finally:
            self._unblock(saved)
        if best is None:
            return False
        if carrying:
            self.curr_path, self.next_path = best[1], None
        else:
            # curr_path holds the planned leg from the pickup to the drop-off
            self.curr_path, self.next_path = best[1], self.curr_path
        return True

    
    def _cell_of(self, obj):
        return self.coord_to_map(Point({'x': obj["position"]["x"], 'y': obj["position"]["y"]}))

    def find_next(self, start_p: Point):
        """
        Plan the next trip: robot -> item to pick up -> drop-off cell.
        Sets curr_path, next_path, next_block (and next_target).
        """
        if self.role == "naturalist":
            pickups = self._naturalist_pickups()
            self._plan(start_p, pickups, self.brick_targets())
            if self.curr_path is None:
                # Supply empty: move a planted tree off a brick-less cell onto
                # a brick cell that has no tree
                moves = [(tree_id, "trees", cell, 1) for tree_id, cell in self.misplaced_trees()]
                self._plan(start_p, moves, self.brick_targets())
            if self.curr_path is None:
                # Every brick cell is planted (or unreachable): plant close to
                # our own base, never cutting off any part of the board
                self._plan(start_p, pickups, self.fallback_targets(), keep_all_open=True)
        else:
            self._plan(start_p, self._builder_pickups(), [(cell, 0) for cell in self.base])

    def _in_tree_cell(self, cell):
        """True if the cell is on the board and holds a tree (or is no-go)."""
        return 0 <= cell.x < NUM_CELLS_WIDTH and 0 <= cell.y < NUM_CELLS_HEIGHT \
            and self.board[cell.y][cell.x] in (-1, -2, -3)    # not -4: the enemy moves on

    def near_obstacle(self, point):
        """
        World point -> True if any of the 8 cells around its cell is a tree
        (or no-go) cell. Cutting a corner at such a waypoint would clip it.
        """
        c = self.coord_to_map(point)
        for dy in (-1, 0, 1):
            for dx in (-1, 0, 1):
                x, y = c.x + dx, c.y + dy
                if (dx or dy) and 0 <= x < NUM_CELLS_WIDTH and 0 <= y < NUM_CELLS_HEIGHT \
                        and self._is_obstacle(x, y):
                    return True
        return False

    def misplaced_trees(self):
        """
        (id, cell) of planted trees doing nothing: on a cell without bricks, or
        a second tree on a brick cell that already has one.
        """
        trees = []
        kept = set()    # brick cells already blocked by one tree
        for tree_id, tree in sorted(self.curr["trees"].items()):
            if tree_id in self.supply or tree_id == self.carrying_id:
                continue
            cell = self._cell_of(tree)
            if not (0 <= cell.x < NUM_CELLS_WIDTH and 0 <= cell.y < NUM_CELLS_HEIGHT):
                continue
            if cell in self.brick_cells and cell not in kept:
                kept.add(cell)
            else:
                trees.append((tree_id, cell))
        return trees

    def plan_attack_pickup(self, start):
        """
        Naturalist attack: route to a tree that guards no brick (cherry first,
        then the shortest route) to ram the enemy with. Sets curr_path and
        next_block like find_next, with no drop-off. False if there is none.
        """
        best = None
        for tree_id, cell in self.misplaced_trees():
            back = self.routes(cell)    # the tree's cell is an obstacle: search from it
            path = self.path_to(back, start)
            if not path:
                continue
            score = (self.curr["trees"][tree_id]["type"] != "cherry", back[start][0])
            if best is None or score < best[0]:
                best = (score, tree_id, cell, path[::-1])
        if best is None:
            return False
        _, tree_id, cell, path = best
        self.curr_path, self.next_path, self.next_target = path, None, None
        self.next_block = {'id': tree_id, 'key': 'trees', 'location': cell}
        return True

    def has_work(self):
        """Naturalist: anything to plant or move? Cheap, no path search."""
        if self.supply:
            return True
        return bool(self.brick_targets()) and bool(self.misplaced_trees())

    def brick_points(self, block):
        """
        Net points for fetching this brick: what it scores in the base, minus
        the penalty for entering its cell if a tree stands there.
        """
        points = STEEL_POINTS if block["type"] == "steel" else BRICK_POINTS
        cell = self._cell_of(block)
        if self._in_tree_cell(cell):
            # A cherry costs 2 to enter, any other tree (or no-go cell) 1
            cherry = any(t["type"] == "cherry" and self._cell_of(t) == cell
                         for t in self.curr["trees"].values())
            points -= CHERRY_CELL_PENALTY if cherry else TREE_CELL_PENALTY
        return points

    def _builder_pickups(self):
        """
        (id, key, cell, cost factor) for every brick worth fetching. The
        factor is 1 / net points, so _plan picks the lowest distance per point:
        a brick under a tree (2 - 1 = 1 point) wins only when it is less than
        half as far as a free one (2 points).
        """
        pickups = []
        for block_id, block in self.curr["construction_material"].items():
            points = self.brick_points(block)
            if points <= 0:
                continue    # costs more than it scores
            pickups.append((block_id, "construction_material", self._cell_of(block), 1.0 / points))
        return pickups

    def _naturalist_pickups(self):
        """Trees from the supply, any type: per cell the one nearest the robot."""
        r = self.curr_robot
        trees = sorted(self.supply.values(), key=lambda t: hypot(
            t["position"]["x"] - r.x, t["position"]["y"] - r.y))
        pickups = []
        seen = set()
        for tree in trees:
            cell = self._cell_of(tree)
            if cell in seen:
                continue
            seen.add(cell)
            pickups.append((tree["id"], "trees", cell, 1))
        return pickups

    def drop_point(self, cell, approach):
        """
        Where in `cell` to put the tree (world coords): inside the cell by
        PLACE_EDGE_MARGIN, at least PLACE_BRICK_CLEARANCE from every brick, and
        of those the point nearest `approach` (where we come from) - preferring
        ones reachable in a straight line past the bricks - so we never
        drive over the bricks to get there. No such point: the one furthest
        from the bricks.
        """
        x0, y0 = 50 + 500 * cell.x + PLACE_EDGE_MARGIN, 50 + 500 * cell.y + PLACE_EDGE_MARGIN
        size = 500 - 2 * PLACE_EDGE_MARGIN
        bricks = [Point(b["position"]) for b in self.curr["construction_material"].values()
                  if self._cell_of(b) == cell]
        steps = max(1, size // 50)
        best = best_far = None
        for i in range(steps + 1):
            for j in range(steps + 1):
                p = Point({'x': x0 + size * i / steps, 'y': y0 + size * j / steps})
                clear = min((hypot(p.x - b.x, p.y - b.y) for b in bricks), default=float('inf'))
                if clear >= PLACE_BRICK_CLEARANCE:
                    # Prefer spots we can drive to in a straight line past the
                    # bricks (no swerving around them), then the nearest
                    straight = all(_seg_point_dist(approach.x, approach.y, p.x, p.y, b.x, b.y)
                                   >= BLOCK_CLEARANCE for b in bricks)
                    score = (not straight, hypot(p.x - approach.x, p.y - approach.y))
                    if best is None or score < best[0]:
                        best = (score, p)
                if best_far is None or clear > best_far[0]:
                    best_far = (clear, p)
        return best[1] if best else best_far[1]

    def nearest_supply_tree(self, near):
        """(id, tree) of the supply tree nearest to world point `near`, or None."""
        if not self.supply:
            return None
        return min(self.supply.items(), key=lambda kv: hypot(
            kv[1]["position"]["x"] - near.x, kv[1]["position"]["y"] - near.y))

    def mark_planted(self, cell):
        """Remember that a tree was dropped in this cell (map coords)."""
        self.planted.add((cell.x, cell.y))

    def brick_targets(self):
        """(cell, rank) for every still brick cell without a tree, outside both bases."""
        targets = []
        for y in range(NUM_CELLS_HEIGHT):
            for x in range(NUM_CELLS_WIDTH):
                cell = Point({'x': x, 'y': y})
                if self.board[y][x] > 0 and cell not in self.forbidden \
                        and cell not in self.moving_cells \
                        and (x, y) not in self.planted:
                    targets.append((cell, 0))
        return targets

    def fallback_targets(self):
        """
        (cell, rank) for every empty cell outside both bases. Rank is the
        distance in cells to our own (naturalist) base, so the closest cells
        get planted first - short trips. _plan keeps the board open, so the
        base never gets walled in by its own trees.
        """
        targets = []
        for y in range(NUM_CELLS_HEIGHT):
            for x in range(NUM_CELLS_WIDTH):
                cell = Point({'x': x, 'y': y})
                if self.board[y][x] != 0 or cell in self.forbidden \
                        or (x, y) in self.planted:
                    continue
                rank = min(abs(x - b.x) + abs(y - b.y) for b in self.naturalist_base)
                targets.append((cell, rank))
        return targets

    def _reachable_from_supply(self):
        """Free cells reachable from our base (the builder base is a no-go cell)."""
        seen = set()
        queue = deque((c.x, c.y) for c in self.naturalist_base if not self._is_obstacle(c.x, c.y))
        seen.update(queue)
        while queue:
            x, y = queue.popleft()
            for nx, ny in ((x - 1, y), (x + 1, y), (x, y - 1), (x, y + 1)):
                if 0 <= nx < NUM_CELLS_WIDTH and 0 <= ny < NUM_CELLS_HEIGHT \
                        and (nx, ny) not in seen and not self._is_obstacle(nx, ny):
                    seen.add((nx, ny))
                    queue.append((nx, ny))
        return seen

    def _protected_cells(self):
        """
        Cells the naturalist still needs to reach: brick cells without a tree.
        Cutting off an empty cell is fine while planting on bricks
        (fallback planting keeps every cell reachable, see _plan).
        """
        return {(c.x, c.y) for c, _ in self.brick_targets()}

    def _keeps_board_open(self, drop, needed):
        """
        Naturalist: planting in `drop` must not cut our supply off from any
        cell in `needed` (protected cells it can reach now). We can't trap
        ourselves: we stand on a cell we reached without passing `drop`.
        """
        old = self.board[drop.y][drop.x]
        self.board[drop.y][drop.x] = -1
        try:
            return self._reachable_from_supply() >= needed - {(drop.x, drop.y)}
        finally:
            self.board[drop.y][drop.x] = old

    def _plan(self, start_p, pickups, dropoffs, keep_all_open=False):
        """
        Pick the pickup + drop-off with the lowest (rank, distance), where
        distance = robot -> pickup + pickup -> drop-off (times the pickup's factor).
        """
        best_score = None
        best = None
        if self.role == "naturalist":
            # keep_all_open: no tree may cut off any cell (fallback planting
            # next to our base would otherwise wall in the supply and us)
            reachable = self._reachable_from_supply()
            needed = reachable if keep_all_open else self._protected_cells() & reachable
            dropoffs = [(c, r) for c, r in dropoffs if self._keeps_board_open(c, needed)]

        # We may stand in a tree cell (just took a brick from under a tree):
        # treat it as free, else no route can end at the robot
        saved = self.board[start_p.y][start_p.x]
        self.board[start_p.y][start_p.x] = 0 if saved in self.OBSTACLES else saved
        try:
            # Routes are symmetric: search from whichever side has fewer cells
            # (builder: 2 base cells, naturalist: 1-2 supply cells) plus the robot.
            from_robot = self.routes(start_p)
            # A planted tree's cell is an obstacle, so routes can't end there:
            # search from such pickups instead (routes() may start in an obstacle)
            blocked = any(self._in_tree_cell(p[2]) for p in pickups)   # bounds-checked: bricks can lie off the grid
            from_drops = len(dropoffs) <= len(pickups) and not blocked
            searched = {}
            for c in ([d for d, _ in dropoffs] if from_drops else [p[2] for p in pickups]):
                if c not in searched:
                    searched[c] = self.routes(c)

            for item_id, key, cell, factor in pickups:
                path_to_item = self.path_to(from_robot, cell)
                to_item = path_to_item and from_robot[cell][0]
                if path_to_item is None and cell in searched:
                    back = self.path_to(searched[cell], start_p)
                    if back:
                        path_to_item = back[::-1]
                        to_item = searched[cell][start_p][0]
                if path_to_item is None:
                    continue    # item unreachable from the robot

                # Best drop-off from this pickup
                drop_best = None
                for drop_cell, rank in dropoffs:
                    if from_drops:
                        r = searched[drop_cell]
                        path = self.path_to(r, cell)
                        path = path and path[::-1]
                        dist = path and r[cell][0]
                    else:
                        r = searched[cell]
                        path = self.path_to(r, drop_cell)
                        dist = path and r[drop_cell][0]
                    if path is None:
                        continue    # drop-off unreachable from this pickup
                    score = (rank, dist)
                    if drop_best is None or score < drop_best[0]:
                        drop_best = (score, path, drop_cell)
                if drop_best is None:
                    continue

                (rank, drop_dist), path_to_drop, drop_cell = drop_best
                score = (rank, (drop_dist + to_item) * factor)
                if best_score is None or score < best_score:
                    best_score = score
                    best = (item_id, key, cell, path_to_item, path_to_drop, drop_cell)

        finally:
            self.board[start_p.y][start_p.x] = saved

        if best is None:
            self.curr_path = None
            self.next_path = None
            self.next_block = None
            self.next_target = None
            return

        item_id, key, cell, path_to_item, path_to_drop, drop_cell = best
        self.curr_path = path_to_item
        self.next_path = path_to_drop
        self.next_block = {
            'id' : item_id,
            'key' : key,
            'location' : cell
        }
        self.next_target = drop_cell


    def calc_path_dist(self, simp_cand_path):
        """Length of the path in cells (Euclidean sum of the straight legs)."""
        dist = 0.0
        for prev_target, target in zip(simp_cand_path, simp_cand_path[1:]):
            dist += sqrt((target.x - prev_target.x) ** 2 + (target.y - prev_target.y) ** 2)
        return dist
            



    def routes(self, start: Point):
        """
        Any-angle Dijkstra from start over cell centres. Two cells are joined
        when line_of_sight holds; a leg costs its length + LEG_PENALTY (every
        waypoint is a slow-down/turn). Returns {cell: (cost, previous cell)}
        for every reachable free cell.
        """
        if not (0 <= start.x < NUM_CELLS_WIDTH and 0 <= start.y < NUM_CELLS_HEIGHT):
            return {}
        # The start may hold an object (we are standing on it): drive out anyway
        saved = self.board[start.y][start.x]
        self.board[start.y][start.x] = 0
        try:
            # Results only depend on the board (start cell cleared): reuse them
            los_cache, routes_cache = self._cache.setdefault(
                tuple(map(tuple, self.board)), ({}, {}))
            if (start.x, start.y) in routes_cache:
                return routes_cache[(start.x, start.y)]
            # Plain (x, y) tuples inside the loop: Point objects are slow to hash
            free = [(x, y) for y in range(NUM_CELLS_HEIGHT)
                    for x in range(NUM_CELLS_WIDTH) if not self._is_obstacle(x, y)]
            found = {(start.x, start.y): (0.0, None)}
            done = set()
            queue = [(0.0, start.x, start.y)]
            while queue:
                cost, x, y = heapq.heappop(queue)
                if (x, y) in done:
                    continue
                done.add((x, y))
                for v in free:
                    if v in done:
                        continue
                    vx, vy = v
                    key = (x, y, vx, vy) if (x, y) < v else (vx, vy, x, y)
                    seen = los_cache.get(key)
                    if seen is None:
                        seen = los_cache[key] = self.line_of_sight(
                            Point({'x': x, 'y': y}), Point({'x': vx, 'y': vy}))
                    if not seen:
                        continue
                    c = cost + sqrt((vx - x) ** 2 + (vy - y) ** 2) + LEG_PENALTY
                    if v not in found or c < found[v][0]:
                        found[v] = (c, (x, y))
                        heapq.heappush(queue, (c, vx, vy))
            pt = lambda t: None if t is None else Point({'x': t[0], 'y': t[1]})
            best = {pt(cell): (c, pt(prev)) for cell, (c, prev) in found.items()}
            routes_cache[(start.x, start.y)] = best
        finally:
            self.board[start.y][start.x] = saved
        return best

    def path_to(self, routes, end: Point):
        """Waypoints from the routes' start to end, or None if unreachable."""
        if end not in routes or self._is_obstacle(end.x, end.y):
            return None     # an occupied start cell is in routes but is no goal
        path = []
        while end is not None:
            path.append(end)
            end = routes[end][1]
        return path[::-1]

    def find_path(self, start: Point, end: Point):
        return self.path_to(self.routes(start), end)


    def detour(self, points, skip_ids=(), ignore_end=True):
        """
        World-coord path -> the same path plus sidesteps around blocks.
        A leg passing within BLOCK_CLEARANCE of a block gets two points beside
        it, so the robot drives past the block instead of pushing it. Blocks in
        the first/last cell (stood on / picked up) and skip_ids are ignored.
        Only geometry per leg and block - no grid search, cheap on the EV3.
        """
        blocks = self.avoid_blocks(points, skip_ids, ignore_end)
        out = [points[0]]
        for p in points[1:]:
            out += self._detour_leg(out[-1], p, blocks, BLOCK_DETOUR_DEPTH)
        return out

    def _detour_leg(self, a, d, blocks, depth):
        """Points after a, up to and including d, sidestepping the first block hit."""
        length = sqrt((d.x - a.x) ** 2 + (d.y - a.y) ** 2)
        if depth == 0 or length == 0:
            return [d]
        ux, uy = (d.x - a.x) / length, (d.y - a.y) / length     # along the leg
        nx, ny = -uy, ux                                         # sideways
        c = BLOCK_CLEARANCE

        # First block (along the leg) that the robot would hit
        hit = None
        for b in blocks:
            along = (b.x - a.x) * ux + (b.y - a.y) * uy
            side = (b.x - a.x) * nx + (b.y - a.y) * ny
            # c - 1: a sidestep leg runs exactly c from its block, don't re-hit it
            if 0 < along < length and abs(side) < c - 1 and (hit is None or along < hit[0]):
                hit = (along, side)
        if hit is None:
            return [d]

        along, side = hit
        # Pass the block on the side the leg already leans to, else the other
        for s in ((-1, 1) if side > 0 else (1, -1)):
            lat = side + s * c
            p1 = Point({'x': a.x + ux * max(along - c, 0) + nx * lat,
                        'y': a.y + uy * max(along - c, 0) + ny * lat})
            p2 = Point({'x': a.x + ux * min(along + c, length) + nx * lat,
                        'y': a.y + uy * min(along + c, length) + ny * lat})
            if self._segment_free(a, p1) and self._segment_free(p1, p2) and self._segment_free(p2, d):
                return (self._detour_leg(a, p1, blocks, depth - 1)
                        + self._detour_leg(p1, p2, blocks, depth - 1)
                        + self._detour_leg(p2, d, blocks, depth - 1))
        return [d]      # no room on either side (trees/wall): drive through

    def _segment_free(self, a, b, step=100):
        """World segment stays on the board and TREE_CLEARANCE away from tree cells."""
        n = max(1, int(sqrt((b.x - a.x) ** 2 + (b.y - a.y) ** 2) // step))
        for i in range(n + 1):
            x = a.x + (b.x - a.x) * i / n
            y = a.y + (b.y - a.y) * i / n
            if not (50 <= x <= 50 + 500 * NUM_CELLS_WIDTH and 50 <= y <= 50 + 500 * NUM_CELLS_HEIGHT):
                return False
        # Out of tree cells by TREE_CLEARANCE (the robot's half width), not just its centre line
        to_cell = lambda v: (v - 300) / 500     # world -> cell units, centres on integers
        return self._clear_of_obstacles(to_cell(a.x), to_cell(a.y), to_cell(b.x), to_cell(b.y))

    def cells_between(self, a: Point, b: Point):
        """
        Cells the robot goes over between a and b (a and b not included):
        at every column between them, the row below and above the line;
        at every row between them, the column left and right of the line.
        """
        cells = set()

        # Columns between a and b
        (x0, y0), (x1, y1) = (a.x, a.y), (b.x, b.y)
        if x0 > x1:
            x0, y0, x1, y1 = x1, y1, x0, y0
        dx, dy = x1 - x0, y1 - y0
        for x in range(x0 + 1, x1):
            num = y0 * dx + dy * (x - x0)      # line's y here = num / dx
            cells.add((x, num // dx))          # row below (floor)
            cells.add((x, -(-num // dx)))      # row above (ceil)

        # Rows between a and b
        (x0, y0), (x1, y1) = (a.x, a.y), (b.x, b.y)
        if y0 > y1:
            x0, y0, x1, y1 = x1, y1, x0, y0
        dx, dy = x1 - x0, y1 - y0
        for y in range(y0 + 1, y1):
            num = x0 * dy + dx * (y - y0)      # line's x here = num / dy
            cells.add((num // dy, y))          # column left (floor)
            cells.add((-(-num // dy), y))      # column right (ceil)

        return cells
    
    def line_of_sight(self, a: Point, b: Point):
        """
        True if the straight segment from the centre of cell a to the centre
        of cell b touches no obstacle cell. Every cell the segment passes
        through is checked. If the segment passes exactly through a grid
        corner, both neighbouring cells must be free, so the robot never
        squeezes diagonally between two obstacles.
        """
        x, y = a.x, a.y
        dx = abs(b.x - a.x)
        dy = abs(b.y - a.y)
        sx = 1 if b.x > a.x else -1
        sy = 1 if b.y > a.y else -1

        if self._is_obstacle(x, y):
            return False

        ix = iy = 0
        while ix < dx or iy < dy:
            # Which border comes next: vertical (step x) or horizontal (step y)?
            # Compares (0.5 + ix) / dx with (0.5 + iy) / dy without using floats.
            decision = (1 + 2 * ix) * dy - (1 + 2 * iy) * dx

            if decision == 0:
                # Passes exactly through a corner: both side cells must be free
                if self._is_obstacle(x + sx, y) or self._is_obstacle(x, y + sy):
                    return False
                x += sx
                y += sy
                ix += 1
                iy += 1
            elif decision < 0:
                x += sx
                ix += 1
            else:
                y += sy
                iy += 1

            if self._is_obstacle(x, y):
                return False

        for x, y in self.cells_between(a, b):
            if self._is_obstacle(x, y):
                return False
        # The robot is wider than a line: also keep TREE_CLEARANCE from tree cells
        return self._clear_of_obstacles(a.x, a.y, b.x, b.y)

    def _clear_of_obstacles(self, ax, ay, bx, by):
        """Segment in cell units (cell centres are integers) clear of obstacle cells."""
        r = TREE_CLEARANCE / 500    # mm -> cells
        for y in range(max(0, floor(min(ay, by) - 1)), min(NUM_CELLS_HEIGHT, floor(max(ay, by) + 2))):
            for x in range(max(0, floor(min(ax, bx) - 1)), min(NUM_CELLS_WIDTH, floor(max(ax, bx) + 2))):
                if self._is_obstacle(x, y) and \
                        _seg_box_dist(ax, ay, bx, by, x - 0.5, y - 0.5, x + 0.5, y + 0.5) < r:
                    return False
        return True

    def wall_distance(self, frm: Point, to: Point):
        """
        World points: how far past `to` the board's wall is, going straight
        on in the direction frm -> to (0 if `to` is already outside).
        """
        d = hypot(to.x - frm.x, to.y - frm.y)
        if d < 1:
            return float("inf")
        ux, uy = (to.x - frm.x) / d, (to.y - frm.y) / d
        # Walls at the outer cell edges (cell centres at 300 + 500 * i)
        x0, x1, y0, y1 = 50, 50 + 500 * NUM_CELLS_WIDTH, 50, 50 + 500 * NUM_CELLS_HEIGHT
        ts = [((x1 if ux > 0 else x0) - to.x) / ux] if ux else []
        ts += [((y1 if uy > 0 else y0) - to.y) / uy] if uy else []
        return max(0, min(ts))

    def avoid_blocks(self, points, skip_ids=(), ignore_end=True):
        """
        World positions of the blocks a path must not push (see detour).
        ignore_end=False: also the blocks in the last cell (naturalist planting
        there - the bricks stay where they are, the tree goes beside them).
        """
        ends = (self.coord_to_map(points[0]),) + ((self.coord_to_map(points[-1]),) if ignore_end else ())
        return [Point(b["position"]) for i, b in self.curr["construction_material"].items()
                if i not in skip_ids and self.coord_to_map(Point(b["position"])) not in ends]

    def clear_path(self, a: Point, b: Point, blocks):
        """
        World points: True if driving straight a -> b keeps TREE_CLEARANCE from
        tree cells and BLOCK_CLEARANCE from the given blocks (so a waypoint in
        between can be skipped).
        """
        for blk in blocks:
            if _seg_point_dist(a.x, a.y, b.x, b.y, blk.x, blk.y) < BLOCK_CLEARANCE - 1:
                return False
        to_cell = lambda v: (v - 300) / 500     # world -> cell units, centres on integers
        return self._clear_of_obstacles(to_cell(a.x), to_cell(a.y), to_cell(b.x), to_cell(b.y))


def _seg_point_dist(ax, ay, bx, by, px, py):
    dx, dy = bx - ax, by - ay
    t = 0 if dx == dy == 0 else max(0, min(1, ((px - ax) * dx + (py - ay) * dy) / (dx * dx + dy * dy)))
    return hypot(ax + t * dx - px, ay + t * dy - py)


def _seg_box_dist(ax, ay, bx, by, x0, y0, x1, y1):
    """Distance between segment a-b and the box [x0, x1] x [y0, y1] (0 if they touch)."""
    # Does the segment enter the box? (Liang-Barsky clipping)
    t0, t1 = 0.0, 1.0
    dx, dy = bx - ax, by - ay
    for p, q in ((-dx, ax - x0), (dx, x1 - ax), (-dy, ay - y0), (dy, y1 - ay)):
        if p == 0:
            if q < 0:
                break
        elif p < 0:
            t0 = max(t0, q / p)
        else:
            t1 = min(t1, q / p)
    else:
        if t0 <= t1:
            return 0.0
    # Apart: closest is an endpoint to the box or a box corner to the segment
    box = lambda px, py: hypot(max(x0 - px, 0, px - x1), max(y0 - py, 0, py - y1))
    return min(box(ax, ay), box(bx, by),
               *(_seg_point_dist(ax, ay, bx, by, cx, cy) for cx in (x0, x1) for cy in (y0, y1)))
