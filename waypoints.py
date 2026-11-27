#!/home/robot/roboliga/bin/python
# -*- coding: utf-8 -*-

from config import *
from util_classes import Point
from math import floor, sqrt
import heapq

class Waypoint():
    
    def __init__(self):
        # On init create a 2D binary table which is a graph that represents
        # the board state
        self.board = [[0 for _ in range(NUM_CELLS_WIDTH)] for _ in range(NUM_CELLS_HEIGHT)]
        self.base = [Point({ 'x' : 6, 'y': 1}), Point({'x' : 6, 'y' : 2})]
        self.curr = {
            'construction_material' : {},
            'trees' : {}
        }
        self.curr_robot = None

        self.curr_path = None
        self.next_path = None
        self.next_block = None
        self.OBSTACLES = (-1, -2)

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
        self.curr = {
            'construction_material' : {},
            'trees' : {}
        }
        self.board = [[0 for _ in range(NUM_CELLS_WIDTH)] for _ in range(NUM_CELLS_HEIGHT)]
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

                # Anything in the base is ignored (and never a candidate)
                if new_coords in self.base:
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
            self.noPathFound()

        path = self.curr_path
        self.curr_path = self.next_path
        self.next_path = None

        # Already standing on the target cell: the caller expects at least a
        # start and a target, so repeat the point (arrives immediately).
        if len(path) == 1:
            path = [path[0], path[0]]
        return path

    
    def find_next(self, start_p: Point):
        # Routes are symmetric, so one search from the robot and one from each
        # base cell cover every candidate block.
        from_robot = self.routes(start_p)
        from_bases = [self.routes(b) for b in self.base]

        best = None
        for key, block in self.curr["construction_material"].items():
            cell = self.coord_to_map(Point(block["position"]))
            reachable = [r for r in from_bases if cell in r]
            if cell not in from_robot or not reachable:
                continue    # block or base unreachable
            to_base = min(reachable, key=lambda r: r[cell][0])
            cost = from_robot[cell][0] + to_base[cell][0]
            if self.board[cell.y][cell.x] == 2:     # is superblock
                cost /= 2
            if best is None or cost < best[0]:
                best = (cost, key, cell, to_base)

        if best is None:
            self.curr_path = self.next_path = self.next_block = None
            return
        _, key, cell, to_base = best
        self.curr_path = self.path_to(from_robot, cell)
        self.next_path = self.path_to(to_base, cell)[::-1]
        self.next_block = {'id': key, 'location': cell}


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
            free = [Point({'x': x, 'y': y}) for y in range(NUM_CELLS_HEIGHT)
                    for x in range(NUM_CELLS_WIDTH) if not self._is_obstacle(x, y)]
            best = {start: (0.0, None)}
            done = set()
            queue = [(0.0, start.x, start.y)]
            while queue:
                cost, x, y = heapq.heappop(queue)
                u = Point({'x': x, 'y': y})
                if u in done:
                    continue
                done.add(u)
                for v in free:
                    if v in done or not self.line_of_sight(u, v):
                        continue
                    c = cost + sqrt((v.x - x) ** 2 + (v.y - y) ** 2) + LEG_PENALTY
                    if v not in best or c < best[v][0]:
                        best[v] = (c, u)
                        heapq.heappush(queue, (c, v.x, v.y))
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
        return True
