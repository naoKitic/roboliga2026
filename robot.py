#!/home/robot/roboliga/bin/python
# -*- coding: utf-8 -*-

from ev3dev2.motor import LargeMotor, MediumMotor
from ev3dev2.sensor.lego import TouchSensor
from ev3dev2.button import Button
from ev3dev2.motor import OUTPUT_B, OUTPUT_C, OUTPUT_A, OUTPUT_D
from ev3dev2.sensor import INPUT_1


from pid import PID
from util_classes import Point, State
from odometry import RobotOdometry
from connection import Connection
from config import *
import math
from collections import deque
from time import sleep, time
from waypoints import Waypoint
import traceback

# All status output goes through log(); DEBUG_PRINTS = False silences it
log = print if DEBUG_PRINTS else (lambda *args, **kwargs: None)

#### HELPER FUNCTIONS ##################################################

def stop_motors():
    left_motor.stop(stop_action="brake")
    right_motor.stop(stop_action="brake")

# Time between the last two server readings (s): how long each command runs
# before the robot sees what it did (see limit_turn)
last_request = 0.0
tick_dt = 0.1

def limit_turn(turn, angle):
    """
    Cap a rotation command so that until the next reading the robot turns at
    most half of the angle still to go. With a slow server a faster turn
    overshoots, the correction overshoots further and the robot spins.
    """
    cap = abs(angle) / (2 * TURN_RATE * tick_dt)
    return min(max(turn, -cap), cap)

def request_state(conn):
    global last_request, tick_dt
    first_fail = None
    stopped = False
    for _ in range(600):
        try:
            state = conn.request()
        except Exception as err:
            log("Connections error, retrying...", err)
            state = -1
        else:
            if state == -1:
                log("Connections error, retrying... (-1)")

        if state != -1:
            now = time()
            tick_dt = min(max(now - last_request, 0.02), 1.0)
            last_request = now
            return state

        # One failed request is common: keep driving on the last command and
        # only stop when the server stays unreachable
        first_fail = first_fail or time()
        if not stopped and time() - first_fail >= REQUEST_STOP_AFTER:
            stop_motors()
            stopped = True
        check_button()
        sleep(0.1)

    raise Exception("Could not get game state from the server")

def check_game_on(game_state):
    game_on = game_state['game_on']
    if not game_on and not IGNORE_GAME_ON:
        raise Exception("Game state off")
            
def check_game_time(game_state):
    time_left = game_state['time_left']
    if time_left <= 0 and not IGNORE_TIMER:
        raise Exception("Time ran out")

def check_robot(game_state):
    """Robot not seen by the camera: stop and wait. Returns the freshest game state."""
    if ROBOT_ID in game_state['robots']:
        return game_state
    stop_motors()
    log("Robot not found, waiting...")
    while ROBOT_ID not in game_state['robots']:
        check_button()
        sleep(0.1)
        game_state = request_state(conn)
        check_game_on(game_state)
    log("Robot found again")
    return game_state


def check_button():
    if btn.down: 
        raise Exception("Button pressed")

def check_game_pause(game_state):
    """Block while the game is paused. Returns the freshest game state."""
    if IGNORE_PAUSE:
        return game_state
    if game_state['game_paused']:
        stop_motors()
    while game_state['game_paused']:
        check_button()
        sleep(0.1)
        game_state = request_state(conn)
        check_game_on(game_state)
    return game_state


def get_angle(p1, a1, p2) -> float:
    """
    Izračunaj kot, za katerega se mora zavrteti robot, da bo obrnjen proti točki p2.
    Robot se nahaja v točki p1 in ima smer (kot) a1.
    """

    a = math.degrees(math.atan2(p2.y-p1.y, p2.x - p1.x))

    return (a - a1 + 180) % 360 - 180

def get_distance(p1: Point, p2: Point) -> float:
    """
    Evklidska razdalja med dvema točkama na poligonu.
    """
    return math.sqrt((p2.x-p1.x)**2 + (p2.y-p1.y)**2)
    
# Per-trip time breakdown (seconds per phase), printed after every trip so we
# can see where the time goes: driving states, server waits, arm, backing up
trip_times = {}
BLOCKING = ('arm', 'backup', 'unstick', 'grabmove')     # timed inside a tick, not part of the state

def add_time(phase, seconds):
    trip_times[phase] = trip_times.get(phase, 0.0) + seconds

def blocked_time():
    return sum(trip_times.get(k, 0.0) for k in BLOCKING)

def move_grapple(medium_motor, position, timeout=GRAPPLE_RESET_TIMEOUT):
    # Absolute target (encoder zeroed once at startup with the arm raised), so a
    # stalled move never shifts where "up"/"down" are. brake=True -> hold, so the
    # arm keeps pressing down on the block while driving.
    start = time()
    medium_motor.on_to_position(speed=GRAPPLE_SPEED, position=position, brake=True, block=False)
    medium_motor.wait_until_not_moving(timeout=timeout * 1000)
    add_time('arm', time() - start)

def reset_grapple(medium_motor):
    move_grapple(medium_motor, GRAPPLE_UP)

def do_grapple(medium_motor):
    move_grapple(medium_motor, GRAPPLE_DOWN)
    
def forward_speeds(distance, angle, turn_max=FWD_TURN_MAX):
    """
    Wheel speeds (left, right) for driving toward a point while steering.
    The forward speed is shrunk with the heading error and capped so that the
    steering correction never gets clipped by SPEED_MAX - that way the robot
    curves toward the target instead of having to stop and rotate.
    """
    base = PID_frwd_base.update(measurement=distance)
    turn = PID_frwd_turn.update(measurement=angle)
    base = min(max(base, -SPEED_BASE_MAX), SPEED_BASE_MAX)
    turn = limit_turn(min(max(turn, -turn_max), turn_max), angle)

    forward = -base * max(FWD_MIN_SCALE, math.cos(math.radians(min(abs(angle), 90))))
    # Geared up: full speed only when lined up; curving, fall back to the pre-gear
    # speed so the arc is as tight as before instead of GEAR_RATIO times wider
    aligned = max(0, 1 - abs(angle) / FULL_SPEED_ANGLE)
    slow = SPEED_BASE_MAX / GEAR_RATIO
    forward = min(forward, slow + (SPEED_BASE_MAX - slow) * aligned)
    forward = min(forward, SPEED_MAX - abs(turn))
    return forward - turn, forward + turn

# robot location and block location are dicts given from request
settle = []     # move_to_grapple: (time, error, lateral) read while standing lined up
creep = []      # move_to_grapple: (time, distance) while creeping toward the block
# move_to_grapple: failed settle checks in the current grab attempt
grab_track = {'last': 0, 'tries': 0}

def move_to_grapple(robot_location, block_location, grapple_distance=GRAPPLE_DISTANCE,
                    kp=GRAPPLE_APPROACH_KP, speed_max=GRAPPLE_APPROACH_SPEED, speed_min=GRAPPLE_SPEED_MIN,
                    dist_tol=GRAPPLE_DISTANCE_TOL, lat_tol=GRAPPLE_LATERAL_TOL, settle_time=GRAPPLE_SETTLE_TIME):
    """
    Line up so the block is grapple_distance (+- GRAPPLE_DISTANCE_TOL) away and
    at most GRAPPLE_LATERAL_TOL off the grapple's centre line. Once lined up,
    stand still for GRAPPLE_SETTLE_TIME and grab only if the average of the
    readings taken meanwhile still holds: the server's position lags (readings
    taken while moving are out of date) and is noisy (one reading can be off).
    dist_tol / lat_tol / settle_time: placing a tree only needs it to land in
    its 500 mm cell, so PLACE passes a loose window and no standing still.
    Returns (speed_left, speed_right, grapple).
    """
    robot_point = Point(robot_location['position'])
    block_point = Point(block_location['position'])
    robot_dir = robot_location['dir']

    distance = get_distance(robot_point, block_point)
    # robot heading -> block, corrected for a grapple/marker that sits off-centre
    angle = get_angle(robot_point, robot_dir, block_point) - GRAPPLE_ANGLE_OFFSET
    error = distance - grapple_distance
    lateral = distance * math.sin(math.radians(angle))  # block's offset from the centre line

    now = time()
    if now - grab_track['last'] > 0.5:
        grab_track['tries'] = 0     # new grab attempt: forget the previous one
    grab_track['last'] = now

    if settle and now - settle[-1][0] > 0.5:
        del settle[:]   # left over from an earlier, interrupted grab attempt
    in_range = abs(error) <= dist_tol
    if in_range and abs(lateral) <= lat_tol and settle_time <= 0:
        return 0, 0, True       # no settle wanted (placing): lined up is enough
    if settle or (in_range and abs(lateral) <= lat_tol):
        # Lined up (or checking it): stand still and collect readings
        del creep[:]
        settle.append((time(), error, lateral))
        if settle[-1][0] - settle[0][0] < settle_time:
            return 0, 0, False
        error = sum(r[1] for r in settle) / len(settle)
        lateral = sum(r[2] for r in settle) / len(settle)
        del settle[:]
        if abs(error) <= dist_tol and abs(lateral) <= lat_tol:
            return 0, 0, True
        # Just missed again: the readings are noisier than the tight window.
        # After a few tries settle for the loose window instead of looping.
        grab_track['tries'] += 1
        if grab_track['tries'] >= GRAPPLE_MAX_TRIES \
                and abs(error) <= GRAPPLE_DISTANCE_TOL_LOOSE \
                and abs(lateral) <= GRAPPLE_LATERAL_TOL_LOOSE:
            log("Grab: close enough after %d tries" % grab_track['tries'])
            return 0, 0, True
        # Not lined up after all: correct using the averaged reading
        in_range = abs(error) <= dist_tol
        angle = math.degrees(math.asin(max(-1, min(1, lateral / max(distance, 1)))))

    if error < -dist_tol:
        # Overshot: back straight up (the angle is unreliable this close)
        del creep[:]
        back = max(error * kp, -speed_max)
        back = min(back, -speed_min)
        return back, back, False

    turn = PID_frwd_turn.update(measurement=angle)
    if in_range or abs(angle) > ANGLE_TOLERANCE_FORWARD:
        # Right distance but off to the side, or facing the wrong way:
        # rotate in place, but not so slow it stalls
        turn = limit_turn(math.copysign(max(abs(turn), speed_min), turn), angle)
        del creep[:]
        return -turn, turn, False

    # Roughly facing the block: creep closer while steering. If the distance
    # stops shrinking, the block is touching the grapple (sliding along or
    # pinned at the wall) and can't get into range: grab it where it is.
    now = time()
    if creep and now - creep[-1][0] > 0.5:
        del creep[:]    # left over from an earlier grab attempt
    creep.append((now, distance))
    while len(creep) > 2 and now - creep[1][0] >= GRAPPLE_PUSH_TIME:
        creep.pop(0)
    if now - creep[0][0] >= GRAPPLE_PUSH_TIME and creep[0][1] - distance < GRAPPLE_PUSH_PROGRESS:
        del creep[:]
        if abs(lateral) <= max(lat_tol, GRAPPLE_LATERAL_TOL):
            # Seen often? The real touching distance is above GRAPPLE_DISTANCE + TOL
            log("Block touches the grapple at %d mm, grabbing" % distance)
            return 0, 0, True
        turn = limit_turn(math.copysign(max(abs(turn), speed_min), turn), angle)
        return -turn, turn, False       # touching but off to the side: line up
    forward = min(max(error * kp, speed_min), speed_max)
    turn = limit_turn(min(max(turn, -forward), forward), angle)
    return forward - turn, forward + turn, False

# Grabbing a block: measure while standing still, then correct with one exact
# encoder move (no camera in the loop while moving), repeat until lined up.
# Steering on the camera while moving was slow and imprecise: its positions
# lag, so every correction was based on where we had been.
grab = {'phase': None}
# Learned on the robot: how much bigger to make the encoder moves than
# TURN_RATE / MM_PER_MOTOR_DEG say (1 = the config is right). Kept for the
# whole run, so later grabs need fewer rounds.
grab_gain = {'turn': 1.0, 'drive': 1.0}
# Did the last judged move of each kind land where asked (within
# GRAPPLE_TRUST_RESIDUAL)? Then a small final correction needs no check.
grab_trust = {'turn': False, 'drive': False}

def learn_gain(kind, asked, done):
    """
    After a move: we asked for `asked` (deg turned / mm driven) and the camera
    saw the robot do `done`. Scale future moves by the ratio.
    """
    if abs(asked) < GRAIN_MIN[kind]:
        return      # too small to judge
    grab_trust[kind] = abs(asked - done) <= GRAPPLE_TRUST_RESIDUAL * abs(asked)
    if done * asked <= 0:
        return      # noise / went the wrong way
    # Step part of the way toward the new estimate, and never more than 2x at
    # once: noisy readings average out instead of making the scale drift
    ratio = min(max(asked / done, 0.5), 2.0)
    grab_gain[kind] = min(max(grab_gain[kind] * ratio ** GRAIN_RATE, 0.3), 4.0)

def encoder_move(left_deg, right_deg, speed=GRAPPLE_DRIVE_SPEED):
    """
    Turn the wheels by exact motor degrees (encoders), wait until done. A
    short speed ramp at start and end keeps the wheels from slipping at the
    higher speed (the learned grab_gain absorbs what slip is left).
    """
    start = time()
    for motor, deg in ((left_motor, left_deg), (right_motor, right_deg)):
        if abs(deg) >= 0.5:     # round up a tiny correction instead of skipping it
            motor.ramp_up_sp = motor.ramp_down_sp = GRAPPLE_RAMP_MS
            motor.run_to_rel_pos(position_sp=round(deg), speed_sp=speed, stop_action="brake")
    deadline = start + 0.3 + GRAPPLE_RAMP_MS / 1000.0 + 2.0 * max(abs(left_deg), abs(right_deg)) / speed
    sleep(0.02)     # let the motors report 'running' before polling
    while time() < deadline and ('running' in left_motor.state or 'running' in right_motor.state):
        sleep(0.005)
    stop_motors()
    # Ramps also apply to run_forever: switch them off again for normal driving
    left_motor.ramp_up_sp = left_motor.ramp_down_sp = 0
    right_motor.ramp_up_sp = right_motor.ramp_down_sp = 0
    add_time('grabmove', time() - start)

def grab_step(robot_location, block_location, grab_dist):
    """
    One tick of lining up with a block. Stand still for GRAPPLE_LAG (the
    server catches up), average the readings for GRAPPLE_MEASURE_TIME, then:
    - lined up (tight window) -> True: grab now
    - nearly (loose window) -> average longer instead of moving (noise, not
      position, is what's left), then grab
    - else turn by the measured angle and drive the measured distance error
      with the encoders, and measure again
    Readings that still show where we were before the last move (the server
    lagging more than GRAPPLE_LAG) are skipped.
    Returns True (grab), False (keep going) or None (can't line up: give up).
    """
    now = time()
    if grab['phase'] is None:
        grab.update(phase='measure', since=now, readings=[], rounds=0, extra=0, last_lateral=None, asked=None,
                    window=GRAPPLE_MEASURE_TIME, before=None, expect=None, moved_at=0)
    if now - grab['since'] < GRAPPLE_LAG:
        return False
    robot_point = Point(robot_location['position'])
    robot_dir = robot_location['dir']
    # (timed from the end of the move: restarting the measuring window below
    # must not extend it, or a move that fell short would stall us forever)
    if grab['expect'] and now - grab['moved_at'] < GRAPPLE_STALE_TIMEOUT:
        # Still the pose from before the move? Then it's stale: wait
        pose_gap = lambda p: get_distance(robot_point, p[0]) + \
            GRAPPLE_STALE_DEG_MM * abs((robot_dir - p[1] + 180) % 360 - 180)
        if pose_gap(grab['before']) < pose_gap(grab['expect']):
            grab['since'] = now - GRAPPLE_LAG     # restart the measuring window
            grab['readings'] = []
            return False
    block_point = Point(block_location['position'])
    grab['readings'].append((get_distance(robot_point, block_point),
                             get_angle(robot_point, robot_dir, block_point) - GRAPPLE_ANGLE_OFFSET,
                             robot_point.x, robot_point.y, robot_dir))
    if now - grab['since'] < GRAPPLE_LAG + grab['window'] or len(grab['readings']) < 2:
        return False

    n = len(grab['readings'])
    avg = lambda i: sum(r[i] for r in grab['readings']) / n
    distance, angle = avg(0), avg(1)
    pose = (Point({'x': avg(2), 'y': avg(3)}), avg(4))
    near_tol = abs(distance - grab_dist) <= GRAPPLE_DISTANCE_TOL_LOOSE and \
        abs(distance * math.sin(math.radians(angle))) <= GRAPPLE_LATERAL_TOL_LOOSE
    if near_tol and n < GRAPPLE_FINAL_READINGS:
        # About to decide to grab (or to make a last small correction): one
        # reading is ~5-7 mm off sideways, so average more before trusting it
        grab['window'] += GRAPPLE_MEASURE_TIME
        return False
    error = distance - grab_dist
    lateral = distance * math.sin(math.radians(angle))
    if grab.get('asked') and grab['asked'][1] > 0:
        # Drove forward but the block barely got closer: it's touching the
        # grapple and getting pushed along. Grab it here instead of pushing on
        # (the drive gain would also learn to push ever harder).
        moved = get_distance(pose[0], grab['before'][0])
        closed = grab['asked'][1] - error
        if moved >= GRAPPLE_PUSH_MIN_MOVE and closed < moved * 0.5 \
                and abs(lateral) <= GRAPPLE_LATERAL_TOL_LOOSE:
            print("Grab: block pushed along (moved %d mm, %d mm closer), grabbing at %d mm"
                  % (moved, closed, distance))
            return True
    if grab.get('asked') and grab.get('before'):
        # What did the last move really do? Compare our own pose before and
        # after (not the angle to the block: that grows as we get closer)
        asked_turn, asked_drive = grab['asked']
        before_point, before_dir = grab['before']
        turned = (pose[1] - before_dir + 180) % 360 - 180
        heading = math.radians(before_dir + turned)
        driven = (pose[0].x - before_point.x) * math.cos(heading) + \
                 (pose[0].y - before_point.y) * math.sin(heading)
        learn_gain('turn', asked_turn, turned)
        learn_gain('drive', asked_drive, driven)
        grab['asked'] = None
    # Always printed (one line per round): shows on the robot how lining up goes
    print("Grab round %d: distance error %d mm, sideways %d mm (%d readings), gains turn %.2f drive %.2f"
          % (grab['rounds'], error, lateral, n, grab_gain['turn'], grab_gain['drive']))

    if abs(error) <= GRAPPLE_DISTANCE_TOL and abs(lateral) <= GRAPPLE_LATERAL_TOL:
        return True
    # Small correction left and the moves have been landing where asked:
    # make it and grab straight away - checking with the camera again would
    # cost GRAPPLE_LAG + GRAPPLE_MEASURE_TIME (or more) of standing still
    need_turn = abs(lateral) > GRAPPLE_LATERAL_TOL
    need_drive = abs(error) > GRAPPLE_DISTANCE_TOL
    # Only for a straight drive: small turns are the least precise move (whole
    # motor degrees, gear play x GEAR_RATIO), so after a turn always look again
    if not need_turn and abs(error) <= GRAPPLE_TRUST_DISTANCE and grab_trust['drive']:
        correct(angle, error, lateral, pose)
        print("Grab: trusted final move, grabbing")
        return True
    if abs(error) <= GRAPPLE_DISTANCE_TOL_LOOSE and abs(lateral) <= GRAPPLE_LATERAL_TOL_LOOSE:
        if grab['extra'] >= GRAPPLE_EXTRA_MEASURES:
            return True
        # Nearly there: what's left may just be noise - keep these readings
        # and average over a longer window before moving again
        grab['extra'] += 1
        grab['window'] += GRAPPLE_MEASURE_TIME
        return False

    # Safety net: still off to the same side and clearly worse after a
    # correction = we turned the wrong way - stop instead of circling.
    # (Off to the other side = overshot: the learned scale fixes that.)
    last = grab.get('last_lateral')
    if last is not None and lateral * last > 0 and abs(lateral) > max(1.5 * abs(last), abs(last) + 20):
        print("Grab: correction made it worse (%d -> %d mm sideways), check TURN_RATE" % (last, lateral))
        return None
    grab['last_lateral'] = lateral

    grab['rounds'] += 1
    if grab['rounds'] > GRAPPLE_MAX_ROUNDS:
        return None

    correct(angle, error, lateral, pose)
    grab.update(since=time(), moved_at=time(), readings=[], extra=0, window=GRAPPLE_MEASURE_TIME)
    return False

def correct(angle, error, lateral, pose):
    """Face the block (rotating in place keeps the distance), then cover the gap."""
    heading = pose[1]
    asked_turn = asked_drive = 0
    if abs(lateral) > GRAPPLE_LATERAL_TOL:
        # Same direction as the TURN state: a positive angle (block to that
        # side) means left wheel back, right wheel forward
        turn = angle * grab_gain['turn'] / TURN_RATE    # robot deg -> motor deg
        encoder_move(-turn, turn, GRAPPLE_TURN_SPEED)
        heading += angle
        asked_turn = angle
    drive_mm = 0
    if abs(error) > GRAPPLE_DISTANCE_TOL:
        drive_mm = error
        drive = error * grab_gain['drive'] / MM_PER_MOTOR_DEG   # negative: too close, back up
        encoder_move(drive, drive)
        asked_drive = error
    grab['asked'] = (asked_turn, asked_drive)
    # Where the camera should see us once it catches up (to skip stale readings)
    grab['before'] = pose
    grab['expect'] = (Point({'x': pose[0].x + drive_mm * math.cos(math.radians(heading)),
                             'y': pose[0].y + drive_mm * math.sin(math.radians(heading))}), heading)

def target_item(game_state):
    """
    Live entry of the block/tree we go for (or carry), None if gone.
    Looked up in board.curr (refreshed by board.update every tick), which is
    keyed by block["id"] like next_block. The server's own dict is keyed by
    JSON strings, so an int id never matched there.
    """
    return board.curr.get(board.next_block['key'], {}).get(board.next_block['id'])

def is_stuck(history):
    """
    history: (time, x, y, dir, speed_left, speed_right) per commanded tick.
    Stuck = for STUCK_TIME we kept asking the wheels for real speed, but the
    camera saw the robot neither move nor turn (wall, robot, caught on something).
    """
    while len(history) > 2 and history[-1][0] - history[1][0] >= STUCK_TIME:
        history.popleft()       # keep just over STUCK_TIME of history
    if history[-1][0] - history[0][0] < STUCK_TIME:
        return False
    x0, y0, d0 = history[0][1:4]
    x1, y1, d1 = history[-1][1:4]
    effort = sum(abs(h[4]) + abs(h[5]) for h in history) / (2 * len(history))
    moved = math.hypot(x1 - x0, y1 - y0)
    turned = abs((d1 - d0 + 180) % 360 - 180)
    return effort >= STUCK_SPEED_MIN and moved < STUCK_DISTANCE and turned < STUCK_ANGLE

def unstick(history):
    """Back off opposite to the way we were pushing, then stop."""
    push = sum(h[4] + h[5] for h in history)
    speed = -STUCK_BACKUP_SPEED if push >= 0 else STUCK_BACKUP_SPEED
    left_motor.run_forever(speed_sp=speed)
    right_motor.run_forever(speed_sp=speed)
    sleep(STUCK_BACKUP_TIME)
    add_time('unstick', STUCK_BACKUP_TIME)
    stop_motors()
    history.clear()

def find_enemy(game_state):
    """The other robot's server entry, None if it isn't on the field."""
    for robot_id, robot in game_state['robots'].items():
        if str(robot_id) != str(ROBOT_ID):
            return robot
    return None

def enemy_ahead(game_state, curr, robot_dir):
    """
    Avoidance (not attacking): True if the enemy robot is close and in front
    of us, so driving on would run into it.
    """
    enemy = find_enemy(game_state)
    if enemy is None:
        return False
    e = Point(enemy['position'])
    return get_distance(curr, e) < ENEMY_STOP_DISTANCE \
        and abs(get_angle(curr, robot_dir, e)) < ENEMY_AHEAD_ANGLE

def attack_enemy():
    """
    Naturalist with nothing left to plant or move: ram the enemy robot while
    holding a tree that guards no brick (cherry preferred). Not holding one
    yet: plan the trip to it and return - the main loop drives there and grabs
    it, then calls us again. No such tree: grab the enemy with the arm and push.
    Returns once there is planting/moving work again, a tree pickup is
    planned, or the held tree is lost.
    """
    holding = board.carrying_id is not None
    if not holding and board.plan_attack_pickup(board.start_cell()):
        log("Attack: fetching tree %s to ram with" % board.next_block['id'])
        return
    grabbed = False
    lost_since = None
    next_check = time() + ATTACK_RECHECK_TIME
    PID_frwd_base.reset()
    PID_frwd_turn.reset()
    log("Nothing to plant, attacking" + (" with tree %s" % board.carrying_id if holding else ""))
    try:
        while True:
            game_state = request_state(conn)
            check_game_on(game_state)
            game_state = check_game_pause(game_state)
            check_game_time(game_state)
            game_state = check_robot(game_state)
            check_button()
            board.update(game_state)

            if time() >= next_check:
                next_check = time() + ATTACK_RECHECK_TIME
                if board.has_work():
                    log("Work to do again, stop attacking")
                    if holding:
                        release()
                        board.carrying_id = None
                    return

            me = game_state['robots'][ROBOT_ID]
            me_p = Point(me['position'])
            if holding:
                # Tree stays far from us for a while: it fell out - fetch another
                item = target_item(game_state)
                if item is not None and get_distance(me_p, Point(item['position'])) > CARRY_LOST_DISTANCE:
                    lost_since = lost_since or time()
                    if time() - lost_since >= CARRY_LOST_TIME:
                        log("Attack: lost the tree")
                        reset_grapple(medium_motor)
                        board.carrying_id = None
                        return
                elif item is not None:
                    lost_since = None

            enemy = find_enemy(game_state)
            if enemy is None:
                stop_motors()
                sleep(0.5)
                continue
            enemy_p = Point(enemy['position'])
            distance = get_distance(me_p, enemy_p)
            angle = get_angle(me_p, me['dir'], enemy_p)

            if holding:
                # Run into it with the tree in front, steering gently so it stays in
                speed_left, speed_right = forward_speeds(distance, angle, CARRY_FWD_TURN_MAX)
            else:
                if grabbed and distance > ATTACK_LOST_DISTANCE:
                    log("Enemy got away")
                    stop_motors()
                    reset_grapple(medium_motor)
                    grabbed = False
                    PID_frwd_turn.reset()

                if grabbed:
                    # Shove at full speed, steering after it
                    speed_left, speed_right = forward_speeds(distance, angle)
                else:
                    speed_left, speed_right, grab = move_to_grapple(me, enemy, ATTACK_GRAPPLE_DISTANCE)
                    if grab:
                        stop_motors()
                        do_grapple(medium_motor)
                        grabbed = True
                        PID_frwd_base.reset()
                        PID_frwd_turn.reset()
                        continue

            left_motor.run_forever(speed_sp=round(min(max(speed_left, -SPEED_MAX), SPEED_MAX)))
            right_motor.run_forever(speed_sp=round(min(max(speed_right, -SPEED_MAX), SPEED_MAX)))
            sleep(LOOP_SLEEP)
    finally:
        stop_motors()
        if grabbed:
            reset_grapple(medium_motor)

def go_home():
    """
    Builder with no brick to fetch: drive the shortest route to the nearest
    base cell and stop there. Returns early once a brick to fetch shows up.
    """
    start = board.start_cell()
    if start in board.base:
        return
    routes = board.routes(start)
    paths = [board.path_to(routes, b) for b in board.base]
    paths = [p for p in paths if p]
    if not paths:
        return      # no route home right now: wait where we are
    path = min(paths, key=lambda p: routes[p[-1]][0])
    log("Nothing to fetch, driving home")
    PID_frwd_base.reset()
    PID_frwd_turn.reset()
    PID_turn.reset()
    try:
        for i, cell in enumerate(path[1:], 1):
            goal = board.map_to_coord(cell)
            tol = TOLERANCE if i == len(path) - 1 else TOLERANCE_MID
            while True:
                game_state = request_state(conn)
                check_game_on(game_state)
                game_state = check_game_pause(game_state)
                check_game_time(game_state)
                game_state = check_robot(game_state)
                check_button()
                board.update(game_state)
                if board._builder_pickups():
                    log("Brick to fetch, stop driving home")
                    return
                me = game_state['robots'][ROBOT_ID]
                curr = Point(me['position'])
                if abs(curr.x - goal.x) <= tol and abs(curr.y - goal.y) <= tol:
                    break
                angle = get_angle(curr, me['dir'], goal)
                if abs(angle) > ANGLE_TURN_ENTER:
                    # Facing away: rotate in place instead of a wide arc
                    turn = PID_turn.update(measurement=angle)
                    turn = limit_turn(math.copysign(max(abs(turn), TURN_SPEED_MIN), turn), angle)
                    speed_left, speed_right = -turn, turn
                else:
                    speed_left, speed_right = forward_speeds(get_distance(curr, goal), angle)
                left_motor.run_forever(speed_sp=round(min(max(speed_left, -SPEED_MAX), SPEED_MAX)))
                right_motor.run_forever(speed_sp=round(min(max(speed_right, -SPEED_MAX), SPEED_MAX)))
                sleep(LOOP_SLEEP)
        log("Home, waiting for a brick")
    finally:
        stop_motors()

def release():
    """Open the grapple, then back away so the next trip doesn't drive through what we dropped."""
    stop_motors()
    reset_grapple(medium_motor)
    left_motor.run_forever(speed_sp=-RELEASE_BACKUP_SPEED)
    right_motor.run_forever(speed_sp=-RELEASE_BACKUP_SPEED)
    sleep(RELEASE_BACKUP_TIME)
    add_time('backup', RELEASE_BACKUP_TIME)
    stop_motors()

def abort_trip(reason):
    """Drop the current plan (item missed or gone): raise the arm, plan anew."""
    log(reason + ", replanning")
    stop_motors()
    reset_grapple(medium_motor)
    board.curr_path = None
    board.next_path = None
    board.carrying_id = None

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
    Kp=PID_FWD_TURN_KP,
    Ki=PID_TURN_KI,
    Kd=PID_TURN_KD,
    integral_limit=PID_TURN_INT_MAX)

btn = Button()

# For testing using odometry, will not be used in the actual setting 
# ~ if DEBUG_PRINTS:
# ~ conn = RobotOdometry(MOTOR_LEFT_PORT, MOTOR_RIGHT_PORT, WHEEL_DIAMETER_CM, TRACK_WIDTH_CM)
# ~ else:
url = SERVER_URL + GAME_ID
log('Vzpostavljanje povezave z naslovom ' + url + ' ... ', end='', flush=True)
conn = Connection(url)
    
log('Zakasnitev v komunikaciji s streznikom ... ', end='', flush=True)
log('%.4f s' % (conn.test_delay(num_iters=10)))

targets = []

target_idx = 1
state = State.FORWARD
state_old = State.IDLE
left_motor = LargeMotor(MOTOR_LEFT_PORT)
right_motor = LargeMotor(MOTOR_RIGHT_PORT)
# The 24:8 gear pair reverses the wheels: flip the motors so + is still forward
left_motor.polarity = LargeMotor.POLARITY_INVERSED
right_motor.polarity = LargeMotor.POLARITY_INVERSED

medium_motor = MediumMotor(OUTPUT_D)

speed_left = 0
speed_right = 0

board = Waypoint()

# The arm must be raised at startup: this position becomes GRAPPLE_UP (0)
medium_motor.reset()

#### MAIN LOOP #########################################################
# ~ for point in targets:
    # ~ board.set_target(point.x, point.y)

# ~ board.__str__()
try:
    is_block_path = True
    
    game_state = request_state(conn)
    game_on = game_state['game_on']
    while not game_on and not IGNORE_GAME_ON:
        game_state = request_state(conn)
        game_on = game_state['game_on']
        sleep(0.1)
    game_state = check_robot(game_state)
    
    board.update(game_state)
    
    arrived = False
    state_changed = False
    last_debug = 0
    
    # Main loop
    while True:
        target_idx = 1
        state = State.FORWARD
        state_old = State.IDLE
        arrived = False 
        lost_since = None
        item_missing_since = None   # grab: target not seen since (camera flicker)
        history = deque()
        stuck_count = 0
        enemy_since = None      # when the enemy started blocking us (avoidance)
        enemy_next_try = 0      # next time to try a route around it
         
        trip_times.clear()
        plan_start = time()
        targets = board.get_path()
        add_time('plan', time() - plan_start)
        log("Planned in %.2f s" % (time() - plan_start))
        target = None

        if targets is None:
            # No trip to make
            if ATTACK_ENABLED and ROLE == "naturalist" and not board.has_work():
                # All trees placed and none to move: go push the enemy around
                attack_enemy()
                is_block_path = True    # next trip: fetch the planned tree / plan anew
                continue
            # Nothing to do (or no route to it right now): stand still, look again
            if ROLE == "builder":
                go_home()   # builder waits for new bricks in its base
            stop_motors()
            log("No path, waiting...")
            sleep(1)
            game_state = request_state(conn)
            check_game_on(game_state)
            game_state = check_game_pause(game_state)
            check_game_time(game_state)
            game_state = check_robot(game_state)
            check_button()
            board.update(game_state)
            continue

        # Naturalist carrying a tree: the last waypoint is the cell to plant
        # in, which is approached in PLACE instead of driven onto
        is_place_path = ROLE == "naturalist" and not is_block_path
        # Naturalist going to the supply: which tree is decided on arrival
        # (nearest to us), then followed by position - in the packed supply the
        # camera's ids can swap, and the one picked when planning may be behind others
        supply_pickup = ROLE == "naturalist" and is_block_path and board.next_block is not None \
            and board.next_block['location'] in board.naturalist_base
        pick_pos = None
        
        if len(targets) >= 2:
            targets_raw = []
            for target in targets:
                target_raw = board.map_to_coord(target)
                targets_raw.append(target_raw)
            
                if DEBUG_PRINTS:
                    targets_coords = board.coord_to_map(target_raw)
                    log(str(targets_coords.x) + ", " + str(targets_coords.y))

            # Start from where we really are, then sidestep blocks on the way
            # (the block we go for / carry is not one to avoid)
            targets_raw[0] = board.curr_robot
            skip = (board.next_block['id'],) if board.next_block else ()
            if is_place_path:
                # Planting: not the cell centre (bricks lie there) but a spot
                # in the cell clear of the bricks, on the side we come from.
                # The bricks in that cell are to be driven around, not pushed.
                targets_raw[-1] = board.drop_point(board.next_target, targets_raw[-2])
            targets = board.detour(targets_raw, skip_ids=skip, ignore_end=not is_place_path)
            avoid = board.avoid_blocks(targets_raw, skip, ignore_end=not is_place_path)
            target = targets[1]
            # Waypoints next to a tree cell: reach them precisely and turn on
            # the spot, curving early there would cut over the tree cell
            tight = [board.near_obstacle(p) for p in targets]
        else:
            raise Exception("Path needs at least a start and a target")

        if is_place_path and len(targets) == 2:
            state = State.PLACE


        speed_left = 0
        speed_right = 0
        left_motor.run_forever(speed_sp=speed_left)
        right_motor.run_forever(speed_sp=speed_right)

        # Go to final target
        trip_start = time()
        tick_prev = None
        while not arrived:

            tick_start = time()
            if tick_prev is not None:
                # Last tick's time goes to the state it ran in (minus arm/backup)
                add_time(str(tick_prev_state), tick_start - tick_prev - (blocked_time() - blocked_prev))
            tick_prev, tick_prev_state, blocked_prev = tick_start, state, blocked_time()
            carry_info = ""
            game_state = request_state(conn)
            server_time = time() - tick_start
            add_time('server', server_time)

            check_game_on(game_state)
            game_state = check_game_pause(game_state)
            check_game_time(game_state)
            game_state = check_robot(game_state)
            check_button()

            # ~ # The block we are going for is gone (taken by someone else):
            # ~ # drop the plan and pick a new block.
            # ~ if is_block_path or state == State.GRAB_BLOCK:
                # ~ block_id = board.next_block['id']
                # ~ if block_id not in game_state['objects']['construction_material']:
                    # ~ print("Block " + str(block_id) + " is gone, replanning")
                    # ~ board.update(game_state)    # so the gone block isn't picked again
                    # ~ board.curr_path = None
                    # ~ board.next_path = None
                    # ~ is_block_path = True
                    # ~ arrived = True
                    # ~ continue

            if state != state_old:
                state_changed = True
            else:
                state_changed = False
            state_old = state
            
            curr = Point(game_state['robots'][ROBOT_ID]['position'])
            robot_dir = game_state['robots'][ROBOT_ID]['dir']
            
            board.update(game_state)

            # Carrying (delivery legs): turn in place early but gently so the
            # block doesn't slip out, then drive the straights at full speed -
            # instead of a slow, wide arc with the forward speed cut by cos(angle)
            carrying = not is_block_path
            turn_enter = CARRY_ANGLE_TURN_ENTER if carrying else ANGLE_TURN_ENTER
            turn_exit = CARRY_ANGLE_TURN_EXIT if carrying else ANGLE_TURN_EXIT

            # Carrying: if the item stays far from us, the grab missed (or it
            # fell out) - go find something to pick up again.
            if not is_block_path and state != State.GRAB_BLOCK:
                item = target_item(game_state)
                if item is None and ROLE == "builder" and target_idx >= len(targets) - 1 \
                        and get_distance(curr, targets[-1]) <= GRAPPLE_START_DISTANCE:
                    # Blocks in the base drop out of board.curr: it's delivered.
                    # Release now instead of driving on to the cell centre
                    # (the block sits ahead of us, toward the wall).
                    release()
                    log("Delivered")
                    is_block_path = True
                    arrived = True
                    continue
                # Not seen this tick (camera flicker, e.g. trees packed in the
                # supply, or hidden under the arm) = no news: keep the timer.
                # Only seeing it close to us again proves we still carry it.
                if item is not None:
                    item_dist = get_distance(curr, Point(item['position']))
                    if item_dist > CARRY_LOST_DISTANCE:
                        lost_since = lost_since or time()
                    else:
                        lost_since = None
                    carry_info = f"carried {round(item_dist)} mm"
                else:
                    carry_info = "carried not seen"
                if lost_since is not None and time() - lost_since >= CARRY_LOST_TIME:
                    abort_trip("Not carrying anything")
                    is_block_path = True
                    arrived = True
                    continue

            if supply_pickup and (state == State.GRAB_BLOCK or (
                    state in (State.TURN, State.FORWARD) and target_idx >= len(targets) - 1)):
                found = board.nearest_supply_tree(pick_pos or curr)
                if found and (pick_pos is None or
                              get_distance(pick_pos, Point(found[1]['position'])) <= SUPPLY_TRACK_DIST):
                    board.next_block['id'] = found[0]
                    pick_pos = Point(found[1]['position'])

            # Last leg to the block: hand over to the slow grab approach once
            # near the block itself (it can sit anywhere in its cell, so driving
            # to the cell centre often ran over it).
            if is_block_path and state in (State.TURN, State.FORWARD) \
                    and target_idx >= len(targets) - 1:
                item = target_item(game_state)
                if item is None:
                    abort_trip("Target is gone")
                    arrived = True
                    continue
                if get_distance(curr, Point(item['position'])) <= GRAPPLE_START_DISTANCE:
                    is_block_path = False
                    state = State.GRAB_BLOCK
                    continue

            # Only waypoint-following states can "arrive"; GRAB_BLOCK must not be
            # overridden while we're still standing on the last waypoint.
            if state in (State.TURN, State.FORWARD):
                is_last = target_idx >= len(targets) - 1
                is_tight = not is_last and tight[target_idx]
                tol = TOLERANCE if is_last else (TOLERANCE_TIGHT if is_tight else TOLERANCE_MID)
                reached = abs(curr.x - target.x) <= tol and abs(curr.y - target.y) <= tol
                if not reached and not is_last:
                    # Intermediate waypoint we already drove past (it is behind us,
                    # relative to the leg direction): don't turn around for it.
                    prev = targets[target_idx - 1]
                    behind = (target.x - curr.x) * (target.x - prev.x) + \
                             (target.y - curr.y) * (target.y - prev.y) < 0
                    reached = behind and get_distance(curr, target) <= \
                        (PASS_RADIUS_TIGHT if is_tight else PASS_RADIUS)
                if not reached and not is_last:
                    # A later waypoint already in plain view: head straight for
                    # the furthest one instead of detouring through cell centres
                    for j in range(len(targets) - 1, target_idx, -1):
                        if board.clear_path(curr, targets[j], avoid):
                            target_idx = j - 1      # LOAD_NEXT moves on to j
                            reached = True
                            break
                if reached:
                    log(f"Arrived at ({target.x},{target.y})!")
                    state = State.LOAD_NEXT

            if state == State.LOAD_NEXT:
                target_idx += 1
                if target_idx >= len(targets):
                    if is_block_path:
                        is_block_path = False
                        state = State.GRAB_BLOCK
                    else:
                        # Delivered at the base: release the block
                        release()
                        is_block_path = True
                        arrived = True
                    continue
                else:
                    target = targets[target_idx]
                    log(f"Next target is ({target.x},{target.y})")
                    if is_place_path and target_idx == len(targets) - 1:
                        state = State.PLACE
                        continue
                    # Only rotate in place for a sharp corner; otherwise curve
                    # into the next leg without stopping. Next to a tree cell
                    # a sharper-than-gentle corner is lined up on the spot first.
                    enter = min(TIGHT_ANGLE_TURN_ENTER, turn_enter) if tight[target_idx - 1] \
                        else turn_enter
                    if abs(get_angle(curr, robot_dir, target)) > enter:
                        PID_turn.reset()    # state may stay TURN, so reset explicitly
                        state = State.TURN
                    else:
                        PID_frwd_base.reset()
                        PID_frwd_turn.reset()
                        state = State.FORWARD
                    continue
                    
            elif state == State.IDLE: 
                speed_left = 0
                speed_right = 0
                log("Stopped!")
                
            elif state == State.TURN:
                if state_changed:
                    PID_turn.reset()
                
                angle = get_angle(curr, robot_dir, target)
                turn = PID_turn.update(measurement=angle)
                
                if abs(angle) <= turn_exit:
                    state = State.FORWARD
                    continue

                # Don't crawl: keep a minimum rotation speed
                if abs(turn) < TURN_SPEED_MIN:
                    turn = math.copysign(TURN_SPEED_MIN, turn)
                if carrying:
                    turn = min(max(turn, -CARRY_TURN_SPEED_MAX), CARRY_TURN_SPEED_MAX)
                turn = limit_turn(turn, angle)
                speed_left = -turn
                speed_right = turn
                
            elif state == State.FORWARD:
                if state_changed:
                    PID_frwd_base.reset()
                    PID_frwd_turn.reset()

                angle = get_angle(curr, robot_dir, target)

                distance = get_distance(curr, target)

                # Rotate in place only for a really big heading error, and
                # never right next to the waypoint (the angle is meaningless there)
                if abs(angle) > turn_enter and distance > NEAR_TARGET_RADIUS:
                    state = State.TURN
                    continue

                if ENEMY_AVOID and enemy_ahead(game_state, curr, robot_dir):
                    # Enemy right in front: stop. If it stays, drive around it.
                    speed_left = speed_right = 0
                    now = time()
                    if enemy_since is None:
                        enemy_since, enemy_next_try = now, now + ENEMY_WAIT_TIME
                        log("Enemy ahead, waiting")
                    elif now >= enemy_next_try:
                        enemy_next_try = now + ENEMY_WAIT_TIME
                        if board.reroute(carrying):
                            log("Enemy in the way, driving around it")
                            stop_motors()
                            arrived = True      # the main loop takes the new route
                            continue
                        if not carrying and now - enemy_since >= ENEMY_GIVE_UP_TIME:
                            abort_trip("Enemy blocks the pickup")
                            is_block_path = True
                            arrived = True
                            continue
                else:
                    enemy_since = None
                    speed_left, speed_right = forward_speeds(
                        distance, angle, CARRY_FWD_TURN_MAX if carrying else FWD_TURN_MAX)
                    if is_block_path and target_idx >= len(targets) - 1 and item is not None \
                            and get_distance(curr, Point(item['position'])) <= APPROACH_SLOW_DISTANCE:
                        # Near the block: drop to the pre-gear speed so the stop for the
                        # grab doesn't skid. Scale both wheels to keep the same arc.
                        scale = min(1, APPROACH_SPEED / max(abs(speed_left), abs(speed_right), 1))
                        speed_left, speed_right = speed_left * scale, speed_right * scale
            elif state == State.GRAB_BLOCK:
                if state_changed:
                    PID_frwd_base.reset()
                    PID_frwd_turn.reset()
                    grab_start = time()
                    grab['phase'] = None        # fresh lining up
                    stop_motors()
                if time() - grab_start > GRAB_TIMEOUT:
                    # Safety net: never chase/push one block forever
                    abort_trip("Grab took too long")
                    is_block_path = True
                    arrived = True
                    continue

                robot_location = game_state['robots'][ROBOT_ID]
                block_location = target_item(game_state)
                if block_location is None:
                    # One missing frame is camera flicker; only a while is "gone"
                    item_missing_since = item_missing_since or time()
                    if time() - item_missing_since >= GRAB_MISSING_TIME:
                        abort_trip("Target is gone")
                        is_block_path = True
                        arrived = True
                        continue
                    speed_left = speed_right = 0
                    left_motor.run_forever(speed_sp=0)
                    right_motor.run_forever(speed_sp=0)
                    continue
                item_missing_since = None
                # Block close to the wall ahead: grab from further back so the
                # arm doesn't come down on the wall
                to_wall = board.wall_distance(Point(robot_location['position']),
                                              Point(block_location['position']))
                grab_dist = GRAPPLE_DISTANCE + max(0, GRAPPLE_WALL_REACH - to_wall)
                speed_left = speed_right = 0
                grapple = grab_step(robot_location, block_location, grab_dist)
                if grapple is None:
                    abort_trip("Can't line up with the block")
                    is_block_path = True
                    arrived = True
                    continue

                if grapple:
                    # Stop the wheels first: do_grapple blocks for a while
                    stop_motors()
                    do_grapple(medium_motor)
                    if ROLE == "naturalist":
                        board.carrying_id = board.next_block['id']
                    arrived = True
                    continue

            elif state == State.PLACE:
                if state_changed:
                    PID_frwd_base.reset()
                    PID_frwd_turn.reset()

                # Stop GRAPPLE_DISTANCE before the cell centre, facing it, and
                # release: the tree lands where a grabbed object would be,
                # i.e. near the centre of the target cell
                robot_location = game_state['robots'][ROBOT_ID]
                cell_centre = {'position': {'x': target.x, 'y': target.y}}
                speed_left, speed_right, drop = move_to_grapple(
                    robot_location, cell_centre, dist_tol=PLACE_DISTANCE_TOL,
                    lat_tol=PLACE_LATERAL_TOL, settle_time=0, kp=PLACE_APPROACH_KP,
                    speed_max=PLACE_APPROACH_SPEED, speed_min=PLACE_SPEED_MIN)

                if drop:
                    release()
                    log(f"Planted tree at ({target.x},{target.y})")
                    # Never pick this cell again, even before the server
                    # reports the tree lying there
                    board.mark_planted(board.next_target)
                    board.carrying_id = None
                    is_block_path = True
                    arrived = True
                    continue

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
            history.append((time(), curr.x, curr.y, robot_dir, speed_left, speed_right))
            if is_stuck(history):
                stuck_count += 1
                log(f"Stuck ({stuck_count}x), backing off")
                unstick(history)
                PID_frwd_base.reset()
                PID_frwd_turn.reset()
                PID_turn.reset()
                if stuck_count > STUCK_MAX_RETRIES:
                    stuck_count = 0
                    if is_block_path or state == State.GRAB_BLOCK:
                        # Can't get to this pickup: choose another one
                        abort_trip("Stuck on the way to the pickup")
                        is_block_path = True
                        arrived = True
                        continue
                    if target_idx < len(targets) - 1:
                        # Can't reach this waypoint: go on to the next one
                        state = State.LOAD_NEXT
                        continue
                if state == State.FORWARD:
                    state = State.TURN      # re-aim before driving on
                continue

            left_motor.run_forever(speed_sp=speed_left)
            right_motor.run_forever(speed_sp=speed_right)
            
            # Per-tick status, rate limited: printing (esp. to the EV3 screen) is slow
            if DEBUG_PRINTS and time() - last_debug >= DEBUG_TICK_INTERVAL:
                last_debug = time()
                angle_to_target = get_angle(curr, robot_dir, target)
                log(f"{state} {speed_left}, {speed_right} ({round(curr.x)}, {round(curr.y)}) "
                    f"theta: {round(robot_dir)} angle: {round(angle_to_target)} "
                    f"tick {round((time() - tick_start) * 1000)} ms, server {round(server_time * 1000)} ms "
                    f"{carry_info}")
            sleep(LOOP_SLEEP)

        if tick_prev is not None:
            add_time(str(tick_prev_state), time() - tick_prev - (blocked_time() - blocked_prev))
        # One line per trip, always printed (cheap): where did the time go?
        # 'server' overlaps the state times (it's the wait inside each tick).
        print("Trip %.1f s: " % (time() - trip_start + trip_times.get('plan', 0)) +
              ", ".join("%s %.1f" % kv for kv in
                        sorted(trip_times.items(), key=lambda kv: -kv[1]) if kv[1] >= 0.05))
                
        left_motor.stop(stop_action="brake")
        right_motor.stop(stop_action="brake")

    
except BaseException as err:
    traceback.print_exc()
    # Each cleanup step on its own, so one failing doesn't skip the arm reset
    try:
        stop_motors()
    except BaseException:
        traceback.print_exc()
    try:
        medium_motor.stop_action = "coast"
        medium_motor.off()
        reset_grapple(medium_motor)
    except BaseException:
        traceback.print_exc()    
