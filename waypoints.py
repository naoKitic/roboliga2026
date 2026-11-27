#!/home/robot/roboliga/bin/python
# -*- coding: utf-8 -*-

from config import *
from util_classes import Point
from collections import deque
from math import floor, sqrt
import copy

class Waypoint():

    # Points for collecting a block. A tree on the block's cell is subtracted
    # (tree -1, cherry -2, see update()).
    POINTS_BLOCK = {'wood': 2, 'steel': 4}
    
    def __init__(self):
        # On init create a 2D binary table which is a graph that represents
        # the board state
        self.board = [[0 for _ in range(NUM_CELLS_WIDTH)] for _ in range(NUM_CELLS_HEIGHT)]
        self.base = [Point({ 'x' : 6, 'y': 1}), Point({'x' : 6, 'y' : 2})]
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
        self.next_block = None
        self.OBSTACLES = (-1, -2)
       self.tree_penalty = {}
        self._passable = set()

    def __str__(self):
        return "\n".join(
            "".join(str(cell).rjust(3) for cell in row) for row in self.board
        )
    
    def _is_obstacle(self, x, y):
        if (x, y) in self._passable:
            return False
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
        self.board = [[0 for _ in range(NUM_CELLS_WIDTH)] for _ in range(NUM_CELLS_HEIGHT)]
        self.tree_penalty = {}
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
                    pos = (new_coords.x, new_coords.y)
                    self.tree_penalty[pos] = min(curr_val, self.tree_penalty.get(pos, 0))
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

    def get_path(self):
        if self.curr_path is None and self.next_path is None:
            self.find_next(self.coord_to_map(self.curr_robot))

        if self.curr_path is None:
            raise Exception("No path found")

        path = self.curr_path
        self.curr_path = self.next_path
        self.next_path = None

        # Already standing on the target cell: the caller expects at least a
        # start and a target, so repeat the point (arrives immediately).
        if len(path) == 1:
            path = [path[0], path[0]]
        return path

    
    def find_next(self, start_p: Point):
        min_var = float('inf')
        next_block = None
        curr_path_to_block = None
        curr_path_to_base = None
        

        for key, block in self.curr["construction_material"].items():
            candidate = self.coord_to_map(Point({'x': block["position"]["x"], 'y': block["position"]["y"]}))

            self._passable = {(candidate.x, candidate.y)}

            points = self.block_points(block, candidate)
            if points <= 0:
                continue

            candidate_path_to_base_1 = self.find_path(candidate, self.base[0])
            candidate_path_to_base_2 = self.find_path(candidate, self.base[1])
            if candidate_path_to_base_1 is None and candidate_path_to_base_2 is None:
                continue # base unreachable from this block
            simp_cand_path_to_base_1 = self.simplify_path(candidate_path_to_base_1)
            simp_cand_path_to_base_2 = self.simplify_path(candidate_path_to_base_2)
            # An unreachable base (None path) gets infinite distance so the other one wins
            candidate_dist_to_base_1 = float('inf') if simp_cand_path_to_base_1 is None else self.calc_path_dist(simp_cand_path_to_base_1)
            candidate_dist_to_base_2 = float('inf') if simp_cand_path_to_base_2 is None else self.calc_path_dist(simp_cand_path_to_base_2)
            if candidate_dist_to_base_1 <= candidate_dist_to_base_2:
                candidate_dist = candidate_dist_to_base_1
                simp_cand_path_to_base = simp_cand_path_to_base_1
            else:
                candidate_dist = candidate_dist_to_base_2
                simp_cand_path_to_base = simp_cand_path_to_base_2
            
            candidate_path_to_block = self.find_path(start_p, candidate)
            if candidate_path_to_block is None:
                continue # block unreachable from the robot
            simp_cand_path_to_block = self.simplify_path(candidate_path_to_block)
            candidate_dist += self.calc_path_dist(simp_cand_path_to_block)

            candidate_dist /= points
            if candidate_dist < min_var:
                min_var = candidate_dist
                next_block = {
                    'id' : key,
                    'location' : candidate
                }
                curr_path_to_block = simp_cand_path_to_block
                curr_path_to_base = simp_cand_path_to_base
    
        self.curr_path = curr_path_to_block
        self.next_path = curr_path_to_base
        self.next_block = next_block
        # Keep the chosen block's cell enterable so is_same_path accepts its own route
        self._passable = set() if next_block is None else {(next_block['location'].x, next_block['location'].y)}

    def block_points(self, block, cell: Point):
        """Points for collecting this block: block value + the tree's penalty on its cell."""
        points = self.POINTS_BLOCK.get(block["type"])
        return points + self.tree_penalty.get((cell.x, cell.y), 0)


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
        if self._is_obstacle(end[0], end[1]):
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
                if self._is_obstacle(new_x, new_y):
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

    def simplify_path(self, path, allow_diagonals=True):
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
            corner = anchor + 1
            for j in range(last, anchor + 1, -1):
                if self.line_of_sight(path[anchor], path[j]):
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
                if not self.line_of_sight(path[anchor], path[k]):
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
    
