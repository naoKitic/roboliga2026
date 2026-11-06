#!/home/robot/roboliga/bin/python
# -*- coding: utf-8 -*-

from config import *
from util_classes import Point
from collections import deque
from math import floor

class Waypoint():
    
    def __init__(self, board_width=BOARD_WIDTH, board_height=BOARD_HEIGHT):
        # On init create a 2D binary table which is a graph that represents
        # the board state
        self.board = [[0 for _ in range(NUM_CELLS_HEIGHT)] for _ in range(NUM_CELLS_WIDTH)]
        self.prev = {}
        self.curr_path = []
        
    def __str__(self):
        for i in range(len(self.board[0])):
            for j in range(len(self.board)):
                print(self.board[j][i], end="")
            print()
        
    def update(self, new):
        for block in new:
            if key in self.prev:
                if self.prev[key] != value:
                    self.prev[key] = value
                    
                
            else:
                self.prev[key] = value
        pass
        
    def is_same_path(self):
        for iblock in self.curr_path:
            try: 
                iprev = self.prev['iblock']
            except:
                iprev = -1
            try: 
                icurr = self.curr['iblock']
            except: 
                icurr = -1

            if iprev == -1 and icurr != -1:
                return False
            elif iprev != -1 and icurr == -1:
                return False

        return True
    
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

            row, col = curr

            for dr, dc in directions:
                new_row = row + dr
                new_col = col + dc

                next_point = (new_row, new_col)
                if not (0 <= new_row < rows and 0 <= new_col < cols):
                    continue
                if self.board[new_row, new_col] == 1:
                    continue
                if next_point in visited:
                    continue

                visited.add(next_point)
                parent[next_point] = curr

                queue.append(next_point)
            
    def coord_to_map(coord):
        x = floor((coord.x - 100) / 500 + 0.1)
        y = floor((coord.y - 100) / 500 + 0.1)
        new_point = Point({'x': x, 'y': y})   
        return new_point

    
