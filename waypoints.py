#!/home/robot/roboliga/bin/python
# -*- coding: utf-8 -*-

from config import *
from util_classes import Point
from collections import deque
from math import floor, sqrt
import copy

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
        self.prev = {
            'construction_material' : {},
            'trees' : {},
        }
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
        # -3: builder base, a no-go cell for the naturalist (never set for the builder)
        self.OBSTACLES = (-1, -2, -3)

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
        self.prev = copy.deepcopy(self.curr)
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
    
    def noPathFound(self):      # TODO: move green or end game
        raise Exception("No path found")

    
    def get_path(self):
        if self.curr_path is None and self.next_path is None:
            self.find_next(self.coord_to_map(self.curr_robot))

        if self.curr_path is None:
            if self.role == "naturalist":
                return None     # nothing to plant right now; caller waits
            self.noPathFound()

        path = self.curr_path
        self.curr_path = self.next_path
        self.next_path = None

        # Already standing on the target cell: the caller expects at least a
        # start and a target, so repeat the point (arrives immediately).
        if len(path) == 1:
            path = [path[0], path[0]]
        return path

    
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
                # Every brick cell is planted (or unreachable): wall in the builder
                self._plan(start_p, pickups, self.fallback_targets())
        else:
            self._plan(start_p, self._builder_pickups(), [(cell, 0) for cell in self.base])

    def _builder_pickups(self):
        """(id, key, cell, cost factor) for every brick; steel counts half."""
        pickups = []
        for block_id, block in self.curr["construction_material"].items():
            cell = self._cell_of(block)
            factor = 1
            if 0 <= cell.x < NUM_CELLS_WIDTH and 0 <= cell.y < NUM_CELLS_HEIGHT \
                    and self.board[cell.y][cell.x] == 2:     # is superblock
                factor = 0.5
            pickups.append((block_id, "construction_material", cell, factor))
        return pickups

    def _naturalist_pickups(self):
        """Trees from the supply: cherries first, one tree per cell is enough."""
        cherries = [t for t in self.supply.values() if t["type"] == "cherry"]
        trees = cherries if cherries else list(self.supply.values())
        pickups = []
        seen = set()
        for tree in trees:
            cell = self._cell_of(tree)
            if cell in seen:
                continue
            seen.add(cell)
            pickups.append((tree["id"], "trees", cell, 1))
        return pickups

    def brick_targets(self):
        """(cell, rank) for every brick cell without a tree, outside both bases."""
        targets = []
        for y in range(NUM_CELLS_HEIGHT):
            for x in range(NUM_CELLS_WIDTH):
                cell = Point({'x': x, 'y': y})
                if self.board[y][x] > 0 and cell not in self.forbidden:
                    targets.append((cell, 0))
        return targets

    def fallback_targets(self):
        """
        (cell, rank) for every empty cell outside both bases. Rank is the
        distance in cells to the builder base, so the cells around it get
        planted first and the base ends up walled in.
        """
        targets = []
        for y in range(NUM_CELLS_HEIGHT):
            for x in range(NUM_CELLS_WIDTH):
                cell = Point({'x': x, 'y': y})
                if self.board[y][x] != 0 or cell in self.forbidden:
                    continue
                rank = min(abs(x - b.x) + abs(y - b.y) for b in self.builder_base)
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
        Cutting off an empty cell does no harm - one next to the builder base
        just becomes part of the walled-in pocket around it.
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

    def _plan(self, start_p, pickups, dropoffs):
        """
        Pick the pickup + drop-off with the lowest (rank, distance), where
        distance = robot -> pickup + pickup -> drop-off (times the pickup's factor).
        """
        best_score = None
        best = None
        if self.role == "naturalist":
            needed = self._protected_cells() & self._reachable_from_supply()
            dropoffs = [(c, r) for c, r in dropoffs if self._keeps_board_open(c, needed)]

        for item_id, key, cell, factor in pickups:
            # Best drop-off from this pickup
            drop_best = None
            for drop_cell, rank in dropoffs:
                raw = self.find_path(cell, drop_cell)
                if raw is None:
                    continue    # drop-off unreachable from this pickup
                path = self.simplify_path(raw)
                score = (rank, self.calc_path_dist(path))
                if drop_best is None or score < drop_best[0]:
                    drop_best = (score, path, drop_cell)
            if drop_best is None:
                continue

            path_to_item = self.simplify_path(self.find_path(start_p, cell), start_free=True)
            if path_to_item is None:
                continue    # item unreachable from the robot

            (rank, drop_dist), path_to_drop, drop_cell = drop_best
            score = (rank, (drop_dist + self.calc_path_dist(path_to_item)) * factor)
            if best_score is None or score < best_score:
                best_score = score
                best = (item_id, key, cell, path_to_item, path_to_drop, drop_cell)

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
            



    def find_path(self, start_p: Point, end_p: Point):
        rows = len(self.board)
        cols = len(self.board[0])

        directions = [
            (-1, 0),
            (1, 0),
            (0, -1),
            (0, 1)
        ]
        start = (start_p.x, start_p.y)
        end = (end_p.x, end_p.y)

        for x, y in (start, end):
            if not (0 <= x < cols and 0 <= y < rows):
                return None
        # The goal must be free. The start may be marked as an obstacle (an
        # object lies in the cell the robot is standing in) - we are already there.
        if self.board[end[1]][end[0]] in self.OBSTACLES:
            return None

        queue = deque([start])

        visited = {start}
        parent = {start: None}

        while queue: 
            curr =  queue.popleft()

            if curr == end:
                path = []

                while curr is not None:
                    path.append(Point({"x" : curr[0], "y" : curr[1]}))
                    curr = parent[curr]
                return path[::-1]

            x, y = curr

            for dx, dy in directions:
                new_x = x + dx
                new_y = y + dy

                next_point = (new_x, new_y)
                if not (0 <= new_x < cols and 0 <= new_y < rows):
                    continue
                if self.board[new_y][new_x] in self.OBSTACLES:
                    continue
                if next_point in visited:
                    continue

                visited.add(next_point)
                parent[next_point] = curr

                queue.append(next_point)

        return None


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
    
    def line_of_sight(self, a: Point, b: Point, ignore_start=False):
        """
        True if the straight segment from the centre of cell a to the centre
        of cell b touches no obstacle cell. Every cell the segment passes
        through is checked. If the segment passes exactly through a grid
        corner, both neighbouring cells must be free, so the robot never
        squeezes diagonally between two obstacles.
        With ignore_start, cell a itself may be an obstacle (we stand in it).
        """
        x, y = a.x, a.y
        dx = abs(b.x - a.x)
        dy = abs(b.y - a.y)
        sx = 1 if b.x > a.x else -1
        sy = 1 if b.y > a.y else -1

        if not ignore_start and self._is_obstacle(x, y):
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
        return True

    def simplify_path(self, path, allow_diagonals=True, start_free=False):
        """start_free: the first cell may be an obstacle (the robot stands in it)."""
        if path is None or len(path) <= 2:
            return path

        # Mode 1: keep only the nodes where the direction changes
        if not allow_diagonals:
            result = [path[0]]
            for i in range(1, len(path) - 1):
                prev, curr, nxt = path[i - 1], path[i], path[i + 1]
                if (curr.x - prev.x, curr.y - prev.y) != (nxt.x - curr.x, nxt.y - curr.y):
                    result.append(curr)
            result.append(path[-1])
            return result

        # Mode 2: shortcuts + cutting corners diagonally
        result = [path[0]]
        anchor = 0
        last = len(path) - 1

        while anchor < last:
            # 1) Furthest point we can drive to straight from the anchor
            from_start = start_free and anchor == 0
            corner = anchor + 1
            for j in range(last, anchor + 1, -1):
                if self.line_of_sight(path[anchor], path[j], from_start):
                    corner = j
                    break

            if corner == last:
                result.append(path[last])
                break

            # 2) We'd have to stop at `corner` and turn. Walk along the run,
            #    starting right after the anchor, and check if from that node
            #    a diagonal past the corner is possible. First one that works wins.
            cut = None
            for k in range(anchor + 1, corner):
                if not self.line_of_sight(path[anchor], path[k], from_start):
                    continue
                for t in range(last, corner, -1):          # furthest target first
                    if self.line_of_sight(path[k], path[t]):
                        cut = (k, t)
                        break
                if cut:
                    break

            # 3) Only take the diagonal if it reaches at least as far as
            #    turning at the corner would, so it never adds an extra stop
            if cut:
                after_corner = corner + 1
                for j in range(last, corner + 1, -1):
                    if self.line_of_sight(path[corner], path[j]):
                        after_corner = j
                        break
                if cut[1] < after_corner:
                    cut = None

            if cut:
                k, t = cut
                result.append(path[k])       # drive straight to k ...
                result.append(path[t])       # ... then diagonally past the corner
                anchor = t
            else:
                result.append(path[corner])  # no diagonal possible: normal turn
                anchor = corner

        return result
    
