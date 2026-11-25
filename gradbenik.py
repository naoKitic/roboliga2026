#!/home/robot/roboliga/bin/python
# -*- coding: utf-8 -*-

from ev3dev2.sensor.lego import ColorSensor
from ev3dev2.motor import LargeMotor
from ev3dev2.sensor.lego import TouchSensor
from ev3dev2.motor import MediumMotor
from ev3dev2.sound import Sound
from ev3dev2.button import Button
from ev3dev2.motor import OUTPUT_B, OUTPUT_C, OUTPUT_A, OUTPUT_D
from ev3dev2.sensor import INPUT_1


from pid import *
from util_classes import *
from odometry import *
from connection import *
from config import *
import math
from time import sleep, time
from waypoints import *

#### HELPER FUNCTIONS ##################################################

def get_angle(p1, a1, p2) -> float:
    """
    Izračunaj kot, za katerega se mora zavrteti robot, da bo obrnjen proti točki p2.
    Robot se nahaja v točki p1 in ima smer (kot) a1.
    """
    if TEST_MODE:
        a = math.degrees(math.atan2(p2.x - p1.x, p2.y-p1.y))
    else:
        a = math.degrees(math.atan2(p2.y-p1.y, p2.x - p1.x))
    a_rel = a - a1
    if abs(a_rel) > 180:
        if a_rel > 0:
            a_rel = a_rel - 360
        else:
            a_rel = a_rel + 360

    return a_rel


def get_distance(p1: Point, p2: Point) -> float:
    """
    Evklidska razdalja med dvema točkama na poligonu.
    """
    return math.sqrt((p2.x-p1.x)**2 + (p2.y-p1.y)**2)
    
def reset_grapple(touch_sensor, medium_motor):
    # Slowly lift arms until touch sensor is pressed
    while not touch_sensor.is_pressed:
        medium_motor.on_for_rotations(speed=20, rotations=0.2)
        sleep(0.5)

def grapple(touch_sensor, medium_motor):
    medium_motor.on_for_rotations(speed=-25, rotations=0.21)
    sleep(0.5)

# robot location and block location are dicts given from request
def move_to_grapple(robot_location, block_location):
    robot_point = Point(robot_location['position'])
    block_point = Point(block_location['position'])
    
    robot_dir = robot_location['dir']
    block_dir = block_location['dir']
    
    distance = get_distance(robot_point, block_point)  
    angle = get_angle(robot_point, robot_dir, block_point)

    speed_left = 0
    speed_right = 0
    grapple = False 
    
    # First we check if robot is close enough to the block
    if distance > 100:
        # If it is not we move to the block with PID_frwd_base
        base = PID_frwd_base.update(measurement=distance)
        turn = PID_frwd_turn.update(measurement=angle)
        base = min(max(base, -SPEED_BASE_MAX),
                    SPEED_BASE_MAX)
        speed_right = -base + turn
        speed_left = -base - turn
    else:
        # If it is close we turn it until it is parallel to the block
        angle_to_parallel = (block_dir - robot_dir + 90) % 180 - 90    
            
        # Normalize 
        if angle_to_parallel > 180:
            angle_to_parallel -= 360
        elif angle_to_parallel < -180:
            angle_to_parallel += 360
            
        # we set the angle with ANGLE_TOLERANCE
        if abs(angle_to_parallel) > ANGLE_TOLERANCE:
            # Align robot parallel to block
            turn = PID_frwd_turn.update(measurement=angle_to_parallel)
            speed_right = turn
            speed_left = -turn
        else:
            grapple = True
        
    return speed_left, speed_right, grapple

#### INITIALIZATIONS ###################################################

# Pid for pure turning
PID_turn = PID(
    setpoint=0,
    Kp=PID_TURN_KP,
    Ki=PID_TURN_KI,
    Kd=PID_TURN_KD,
    integral_limit=PID_TURN_INT_MAX)

# Pid for forward speed
PID_frwd_base = PID(
    setpoint=0,
    Kp=PID_STRAIGHT_KP,
    Ki=PID_STRAIGHT_KI,
    Kd=PID_STRAIGHT_KD,
    integral_limit=PID_STRAIGHT_INT_MAX)
    
# Pid for turning while going forward
PID_frwd_turn = PID(
    setpoint=0,
    Kp=PID_TURN_KP,
    Ki=PID_TURN_KI,
    Kd=PID_TURN_KD,
    integral_limit=PID_TURN_INT_MAX)

btn = Button()

# For testing using odometry, will not be used in the actual setting 
# ~ if TEST_MODE:
# ~ conn = RobotOdometry(MOTOR_LEFT_PORT, MOTOR_RIGHT_PORT, WHEEL_DIAMETER_CM, TRACK_WIDTH_CM)
# ~ else:
url = SERVER_URL + GAME_ID
print('Vzpostavljanje povezave z naslovom ' + url + ' ... ', end='', flush=True)
conn = Connection(url)
    
print('Zakasnitev v komunikaciji s streznikom ... ', end='', flush=True)
print('%.4f s' % (conn.test_delay(num_iters=10)))

targets = []

target_idx = 1
state = State.FORWARD
state_old = State.IDLE
left_motor = LargeMotor(MOTOR_LEFT_PORT)
right_motor = LargeMotor(MOTOR_RIGHT_PORT)

medium_motor = MediumMotor(OUTPUT_D)
touch_sensor = TouchSensor(INPUT_1)

speed_left = 0
speed_right = 0

board = Waypoint()
# ~ while not touch_sensor.is_pressed:
    # ~ medium_motor.on_for_rotations(speed=50, rotations=0.2)
    # ~ sleep(0.5)
    

#### MAIN LOOP #########################################################
# ~ for point in targets:
    # ~ board.set_target(point.x, point.y)

# ~ board.__str__()
try:
    game_state = conn.request()
    
    board.update(game_state)
    
    left_motor.run_forever(speed_sp=speed_left)
    right_motor.run_forever(speed_sp=speed_right)
    
    arrived = False
    state_changed = False
    
    blockPath = True
    
    start_raw = Point({'x' : game_state['robots'][ROBOT_ID]['position']['x'], 'y' : game_state['robots'][ROBOT_ID]['position']['y']})
    start = board.coord_to_map(start_raw)
    for i in range(4):
        targets = board.get_path()
        
        targets_raw = []

        for target in targets:
            target_raw = board.map_to_coord(target)
            targets_raw.append(target_raw)
            
            targets_coords = board.coord_to_map(target_raw)
            
            print(str(targets_coords.x) + ", " + str(targets_coords.y))

        targets = targets_raw
        target = targets[1]
        
        target_idx = 1
        state = State.FORWARD
        state_old = State.IDLE
        
        arrived = False        
        
        left_motor.run_forever(speed_sp=speed_left)
        right_motor.run_forever(speed_sp=speed_right)
    
        while not arrived and not btn.down:

            game_state = conn.request()
            
            if game_state == -1:
                raise Exception("Napaka v paketu, ponovni poskus ...")
            
            if state != state_old:
                state_changed = True
            else:
                state_changed = False
            state_old = state
        

            if ROBOT_ID in game_state['robots']:    
                curr = Point(game_state['robots'][ROBOT_ID]['position'])
                robot_dir = game_state['robots'][ROBOT_ID]['dir']
                board.update(game_state)
            else:
                raise Exception("Robot not found in game state...")
                
            game_on = game_state['game_on']
            game_paused = game_state['game_paused']
            time_left = game_state['time_left']
            
            if time_left < 0 or not IGNORE_TIMER:
                break
            
            if abs(curr.x - target.x) <= TOLERANCE and abs(curr.y - target.y) <= TOLERANCE:
                print(f"Arrived at ({target.x},{target.y})!")
                state = State.LOAD_NEXT
                
            if game_on or (not game_paused or IGNORE_PAUSE):
                if state == State.LOAD_NEXT:
                    target_idx += 1
                    if target_idx >= len(targets):
                        if blockPath:
                            state = State.GRAB_BLOCK
                            blockPath = False
                        else:
                            blockPath = True
                            reset_grapple(touch_sensor, medium_motor)
                            arrived = True
                            
                        continue
                    else:
                        target = targets[target_idx]
                        print(f"Next target is ({target.x},{target.y})")
                        state = State.TURN
                        
                elif state == State.IDLE: 
                    speed_left = 0
                    speed_right = 0
                    print("Stopped!")
                    
                elif state == State.TURN:
                    if state_changed:
                        PID_turn.reset()
                    
                    angle = get_angle(curr, robot_dir, target)
                    turn = PID_turn.update(measurement=angle)
                    
                    if abs(angle) <= ANGLE_TOLERANCE:
                        state = State.FORWARD
                        continue
                    
                    speed_left = -turn
                    speed_right = turn
                    
                elif state == State.FORWARD:
                    if state_changed:
                        PID_frwd_base.reset()
                        PID_frwd_turn.reset()
                    
                    distance = get_distance(curr, target)
                    angle = get_angle(curr, robot_dir, target)
                    base = PID_frwd_base.update(measurement=distance)
                    turn = PID_frwd_turn.update(measurement=angle)
                    base = min(max(base, -SPEED_BASE_MAX),
                                SPEED_BASE_MAX)
                    speed_right = -base + turn
                    speed_left = -base - turn
                elif state == State.GRAB_BLOCK:
                    block_id = board.curr_block
                    speed_left, speed_right, grapple = move_to_grapple(game_state['objects']['construction_material'][block_id], game_state['robots'][ROBOT_ID])
                    
                    if grapple:
                        grapple(touch_sensor, medium_motor)
                        arrived = True
                    


                speed_right = round(
                    min(
                        max(speed_right, -SPEED_MAX),
                        SPEED_MAX
                    )
                )
                speed_left = round(
                    min(
                        max(speed_left, -SPEED_MAX),
                        SPEED_MAX
                    )
                )
                left_motor.run_forever(speed_sp=speed_left)
                right_motor.run_forever(speed_sp=speed_right)
                
                angle_to_target = get_angle(curr, robot_dir, target)
                print(f"{speed_left}, {speed_right} ({round(curr.x, 3)}, {round(curr.y, 3)})  theta: {round(robot_dir, 3)} angle: {angle_to_target}")

                if TEST_MODE:
                    angle_to_target = get_angle(curr, robot_dir, target)

                    print(f"{speed_left}, {speed_right} ({round(curr.x, 3)}, {round(curr.y, 3)})  theta: {round(robot_dir, 3)} angle: {angle_to_target}")
                sleep(0.1)
                
        left_motor.stop(stop_action="brake")
        right_motor.stop(stop_action="brake")


    left_motor.stop(stop_action="brake")
    right_motor.stop(stop_action="brake")
    reset_grapple(touch_sensor, medium_motor)    
    medium_motor.stop_action = "coast"
    medium_motor.off()
    
except BaseException as err:
    print(str(err))
    reset_grapple(touch_sensor, medium_motor)    
    medium_motor.stop_action = "coast"
    medium_motor.off()
    
    left_motor.stop(stop_action="brake")
    right_motor.stop(stop_action="brake")
