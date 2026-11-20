#!/home/robot/roboliga/bin/python
# -*- coding: utf-8 -*-

from config import *
from util_classes import Point
from collections import deque
from math import floor
import pdb
import copy

class Waypoint():
    
    def __init__(self):
        # On init create a 2D binary table which is a graph that represents
        # the board state
        self.board = [[0 for _ in range(NUM_CELLS_WIDTH)] for _ in range(NUM_CELLS_HEIGHT)]
        self.base = {Point(6, 1), Point(6, 2)}
        self.prev = {
            'construction_material' : {},
            'trees' : {},
        }
        self.curr = {
            'construction_material' : {},
            'trees' : {}
        }
        
        self.curr_path = []
        
    def __str__(self):
        for i in range(len(self.board[0])):
            for j in range(len(self.board)):
                print(self.board[j][i], end="")
            print()
            
    def coord_to_map(self, coord):
        x = floor((coord.x - 100) / 500 + 0.1)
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
        self.board = [[0 for _ in range(NUM_CELLS_WIDTH)] for _ in range(NUM_CELLS_HEIGHT)]

        for key, blocks in new.items():
            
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
                                    
                curr_block = block["id"] 
                
                new_coords = self.coord_to_map(Point({'x' : block["position"]["x"], 'y' : block["position"]["y"]}))
                
               
                if self.board[new_coords.y][new_coords.x] > 0 and curr_val < 0:
                    self.board[new_coords.y][new_coords.x] = curr_val
                    # ~ curr_point = self.prev[key][curr_block]
                    # ~ prev_coords = curr_point
                    
                    # ~ if prev_coords.x != new_coords.x or prev_coords.y != new_coords.y:
                        # ~ self.board[prev_coords.y][prev_coords.x] = 0
                        # ~ self.board[new_coords.y][new_coords.x] = curr_val
                    
                elif self.board[new_coords.y][new_coords.x] == 0:
                    self.board[new_coords.y][new_coords.x] = curr_val
                
                self.curr[key][curr_block] = new_coords

        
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
    
    def find_next_block(self, start_p: Point):
        min = 999
        next_block = None
        next_path = []
        for candidate in self.curr["construction_material"]:
            candidate_path = self.find_path(start_p, candidate)
            candidate_dist = len(candidate_path)
            candidate_dist += len(self.find_path(candidate, self.base)) # dist there and to base
            if (self.board[candidate.x, candidate.y] == 2):     # is superblock
                candidate_dist /= 2
            if candidate_dist < min:
                min = candidate_dist
                next_block = candidate
                next_path = candidate_path

        self.curr_path = candidate_path
        return (next_block, candidate_path)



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
            if not (0 <= x < cols and 0 <= y < rows) or self.board[y][x] == 1:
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
                if self.board[new_y][new_x] == 1:
                    continue
                if next_point in visited:
                    continue

                visited.add(next_point)
                parent[next_point] = curr

                queue.append(next_point)

        return None
        
            


    
