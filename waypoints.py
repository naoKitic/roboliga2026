#!/home/robot/roboliga/bin/python
# -*- coding: utf-8 -*-

from config import *
from math import floor
from util_classes import Point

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
        pass    
    
    def find_path(self, start, end):
        pass
            
    def coord_to_map(coord):
        x = floor((coord.x - 100) / 500 + 0.1)
        y = floor((coord.y - 100) / 500 + 0.1)
        new_point = Point({'x': x, 'y': y})   
        return new_point

    
