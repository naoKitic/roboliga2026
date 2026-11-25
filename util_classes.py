#!/home/robot/roboliga/bin/python
# -*- coding: utf-8 -*-

from enum import Enum

class Point():
    
    def __init__(self, position):
        self.x = position['x']
        self.y = position['y']
    
    def curr_loc(self):
        return '(' + str(self.x) + ',' + str(self.y) + ')' 
        

class State(Enum):
    
    def __str__(self):
        return str(self.name)
        
    IDLE = 0
    FORWARD = 1
    TURN = 2
    LOAD_NEXT = 3
    GRAB_BLOCK = 4
