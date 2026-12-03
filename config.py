from ev3dev2.motor import LargeMotor, OUTPUT_B, OUTPUT_C, OUTPUT_A, OUTPUT_D 

#### CONFIGURATIONS ####################################################

GEAR_RATIO = 3 # wheel turns per motor turn (24:8 gears). Speeds below that steer/turn/line up
                # are divided by it so the robot moves as before; only SPEED_MAX straights get faster

LOOP_SLEEP = 0.02 # pause per control tick (s); the server request already paces
                  # the loop, a long sleep only makes position updates staler
SPEED_MAX = 1050 # Max allowed speed by any of the motors
SPEED_BASE_MAX = 1050 # Max allowed speed when going forward. Set lower than 
                     # speed max to allow turning at this speed
                     
TOLERANCE = 200 # How close x and y should be to the FINAL waypoint
TOLERANCE_MID = 260 # Same for intermediate waypoints: switching to the next leg
                    # a bit early lets the robot round the corner without stopping
TOLERANCE_TIGHT = 150 # intermediate waypoint next to a tree cell: get this close
                      # (x and y), then rotate in place - no corner cutting
PASS_RADIUS_TIGHT = 200 # ... and only count it as passed when this close
TIGHT_ANGLE_TURN_ENTER = 60 # ... rotate in place there only for a corner sharper than
                            # this (deg); a gentler curve doesn't reach the tree cell
PASS_RADIUS = 450 # An intermediate waypoint that is already behind the robot
                  # and closer than this counts as reached (no spinning back)
ANGLE_TOLERANCE_FORWARD = 50 # grapple only: drive toward the block when the
                             # angle error is below this
ANGLE_TURN_ENTER = 75 # while driving, stop and rotate in place only when the
                      # angle error exceeds this ...
ANGLE_TURN_EXIT = 25  # ... and keep rotating until it is below this (hysteresis)
NEAR_TARGET_RADIUS = 350 # closer than this to a waypoint never rotate in place
                         # (angle to a nearby point swings wildly)
TURN_RATE = 0.6 * GEAR_RATIO # robot rotation (deg/s) per unit of wheel speed when turning in
                # place = wheel diameter / track width (56 mm wheels, 95 mm track).
                # Caps turns so a slow server can't make the robot overshoot and spin.
                # Too high is safe (turns gentler); still swinging back and forth: raise
TURN_SPEED_MIN = 150 / GEAR_RATIO # min wheel speed while rotating in place (avoids crawling)
FWD_TURN_MAX = 500 / GEAR_RATIO # max steering correction while driving forward
CARRY_ANGLE_TURN_ENTER = 30 # carrying a block: turn in place above this heading
CARRY_ANGLE_TURN_EXIT = 10  # error, until below this, then drive straight & fast
CARRY_TURN_SPEED_MAX = 250 / GEAR_RATIO  # carrying: max wheel speed turning in place (block grip)
CARRY_FWD_TURN_MAX = 200 / GEAR_RATIO    # carrying: max steering correction while driving
FULL_SPEED_ANGLE = 15 # forward: full geared speed only at 0 deg heading error, easing
                      # down to SPEED_BASE_MAX / GEAR_RATIO at this error (deg).
                      # Still swerves wide: lower; too slow on straights: raise
FWD_MIN_SCALE = 0.25 # forward speed is scaled by cos(angle error), but never
                     # below this fraction, so the robot arcs instead of stopping
STUCK_TIME = 1.5 # stuck check looks at the last this many seconds:
STUCK_SPEED_MIN = 150 / GEAR_RATIO # ... wheels asked for at least this on average,
STUCK_DISTANCE = 40 # ... but the robot moved less than this (mm)
STUCK_ANGLE = 8 # ... and turned less than this (deg)
STUCK_BACKUP_SPEED = 300 / GEAR_RATIO # then back off at this wheel speed ...
STUCK_BACKUP_TIME = 0.8 # ... for this long (s)
STUCK_MAX_RETRIES = 2 # stuck more often on one trip: skip the waypoint / pickup
BLOCK_CLEARANCE = 200 # sidestep blocks that a leg passes closer than this (mm):
                      # half the robot's width + half a block + some margin
TREE_CLEARANCE = 100 # a straight leg keeps at least this far (mm) from tree cells:
                     # half the robot's width (73) + a little steering error.
                     # Robot clips tree cells: raise; still too many turns: lower
BLOCK_DETOUR_DEPTH = 3 # max nested sidesteps per leg (blocks next to blocks)
LEG_PENALTY = 0.5 # path finding: extra cost (in cells) per waypoint, so a route
                  # only adds a stop/turn when it is at least this much shorter
GRAPPLE_DISTANCE = 180 # distance to the block at which we rotate and grab
GRAPPLE_WALL_REACH = 30 # how far (mm) the lowered arm reaches past the block's centre.
                         # A block closer than this to the wall ahead is grabbed from
                         # further back by the difference, so the arm misses the wall.
                         # Calibrate: arm still hits the wall -> raise
GRAPPLE_RESET_TIMEOUT = 5 # seconds before reset_grapple gives up
GRAPPLE_DISTANCE_TOL = 15 # grab only when the block is GRAPPLE_DISTANCE +- this
                          # away (closer: back up first, it would be under the arm)
GRAPPLE_LATERAL_TOL = 8 # ... and at most this far (mm) off the grapple's centre line
GRAPPLE_SETTLE_TIME = 0.15 # ... still true after standing still this long (s): the
                          # server position lags, readings while moving are stale
GRAPPLE_MAX_TRIES = 1 # after this many settle checks that just miss, grab anyway
                      # if within the loose window below (noise > the tight window)
GRAPPLE_DISTANCE_TOL_LOOSE = 25 # loose window: distance error (mm) ...
GRAPPLE_LATERAL_TOL_LOOSE = 10  # ... and sideways offset (mm)
PLACE_EDGE_MARGIN = 100 # naturalist: drop the tree at least this far (mm) inside the cell
PLACE_BRICK_CLEARANCE = 200 # ... and this far from the bricks in it (not on / against them)
SUPPLY_TRACK_DIST = 80 # naturalist at the supply: keep following the chosen tree if it
                       # shows up within this (mm) of where it was (ids may swap)
PLACE_APPROACH_KP = 3 # naturalist dropping a tree: wheel speed per mm still to go ...
PLACE_APPROACH_SPEED = 500 # ... up to this (motor deg/s) ...
PLACE_SPEED_MIN = 80 # ... and at least this - only +-80 mm is needed, no need to creep
PLACE_DISTANCE_TOL = 80 # naturalist dropping a tree: the cell is 500 mm wide, so
PLACE_LATERAL_TOL = 80  # +- this (mm) is plenty - drop at once, no settle/retries
# Grab: measure standing still, then one exact encoder move, repeat
GRAPPLE_LAG = 0.15 # after stopping, wait this long (s) for the server to catch up ...
GRAPPLE_MEASURE_TIME = 0.1 # ... then average the readings over this long (s)
GRAPPLE_MAX_ROUNDS = 6 # measure+move rounds; then grab if within the loose window, else give up
GRAPPLE_FINAL_READINGS = 5 # deciding to grab (or the last small correction) needs at least
                           # this many readings averaged: one is ~5-7 mm off sideways.
                           # Still grabs off-centre: raise; waits too long: lower
GRAPPLE_EXTRA_MEASURES = 2 # inside the loose window: average this many extra windows
                           # (noise) before grabbing, instead of moving again
GRAPPLE_STALE_TIMEOUT = 0.6 # after a move, skip readings still showing the old pose
                            # (server lag > GRAPPLE_LAG) for at most this long (s)
GRAPPLE_STALE_DEG_MM = 5 # comparing poses: 1 deg of heading counts as this many mm
GRAIN_MIN = {'turn': 4, 'drive': 25} # learn the move scale only from moves at least
                                     # this big (deg / mm): smaller ones are mostly noise
GRAIN_RATE = 0.4 # how fast the scale follows a new measurement (1 = at once)
GRAPPLE_PUSH_MIN_MOVE = 20 # grab: drove at least this far (mm) but the block got less than
                           # half that closer = pushing it: grab where it is
GRAPPLE_TRUST_RESIDUAL = 0.3 # a move that left at most this fraction of itself to go
                             # counts as accurate ("trusted") ...
GRAPPLE_TRUST_LATERAL = 40 # ... then a final correction up to this sideways (mm) ...
GRAPPLE_TRUST_DISTANCE = 60 # ... and this distance error (mm) is made and the block
                            # grabbed at once, without checking with the camera again
GRAPPLE_DRIVE_SPEED = 600 # motor deg/s for the encoder drives while lining up (~880 mm/s
                          # top; short moves never reach it). Wheels slip: lower / longer ramp
GRAPPLE_TURN_SPEED = 250 # motor deg/s for the encoder turns (~450 robot deg/s top)
GRAPPLE_RAMP_MS = 150 # speed ramp (ms, from 0 to full motor speed) at start/end of each move
MM_PER_MOTOR_DEG = 3.14159 * 56 / 360 * GEAR_RATIO # mm driven per motor degree (56 mm
                 # wheels). Calibrate: grabs always short -> raise, always too far -> lower
GRAB_MISSING_TIME = 0.5 # target not seen this long (s) while grabbing = gone
GRAPPLE_ANGLE_OFFSET = 0 # deg; if grabs always miss to one side, the grapple or the
                         # camera marker is off-centre: + aims more left, - more right
GRAPPLE_PUSH_TIME = 1.0 # creeping toward the block for this long (s) ...
GRAPPLE_PUSH_PROGRESS = 15 # ... while getting less than this much (mm) closer = it's
                           # touching the grapple (pushed along / pinned): grab now
GRAB_TIMEOUT = 15 # give up on a block after this long (s) in the grab approach
APPROACH_SLOW_DISTANCE = 900 # last leg: this close (mm) to the block, slow down to ...
APPROACH_SPEED = SPEED_BASE_MAX / GEAR_RATIO # ... this wheel speed, so the grab stop doesn't skid
GRAPPLE_START_DISTANCE = 400 # on the last leg, switch to the grab approach once
                             # the block is this close
GRAPPLE_APPROACH_KP = 3 / GEAR_RATIO # grab approach: wheel speed per mm of distance error
GRAPPLE_APPROACH_SPEED = 600 / GEAR_RATIO # max wheel speed while lining up with the block
GRAPPLE_SPEED_MIN = 80 / GEAR_RATIO # min wheel speed while lining up (so the wheels don't stall)
CARRY_LOST_DISTANCE = 450 # carried item further than this from the robot ...
CARRY_LOST_TIME = 0.4 # ... for this long (s) = grab missed / dropped
GRAPPLE_UP = 0 # arm encoder position when raised (zeroed at startup)

GRAPPLE_DOWN = -170 # arm encoder position when fully down on the block
GRAPPLE_SPEED = 80 # arm speed in %
RELEASE_BACKUP_SPEED = 300 / GEAR_RATIO # after dropping a block/tree, back away at this wheel speed
RELEASE_BACKUP_TIME = 0.6 # ... for this long (s), so the next trip doesn't push it

# Game board parameters
NUM_CELLS_WIDTH = 7
NUM_CELLS_HEIGHT = 4
CELL_WIDTH = 10
CELL_HEIGHT = 10

# Builder scoring: bricks are picked by points per distance driven
BRICK_POINTS = 2 # points for a brick brought to the base
STEEL_POINTS = 4 # same for a steel brick (planner used to value steel double)
TREE_CELL_PENALTY = 1 # points lost for entering a tree cell (brick under a tree)
CHERRY_CELL_PENALTY = 2 # same for a cherry tree cell

# Game mode: "builder" (brings bricks to its base) or
# "naturalist" (plants trees from its base onto brick cells)
ROLE = "naturalist"
BUILDER_BASE = [(6, 1), (6, 2)]      # cells (x, y)
NATURALIST_BASE = [(0, 1), (0, 2)]   # cells (x, y), the tree supply
BRICK_MOVING_DIST = 60 # a brick that shifted more than this (mm) is being moved ...
BRICK_STILL_TIME = 1.5 # ... and counts as moving for this long (s): no planting there
ENEMY_AVOID = True # route around the enemy robot and stop if it is right ahead
                   # (not while attacking it)
ENEMY_CLEARANCE = 250 # planning: cells within this (mm) of the enemy's centre are blocked
ENEMY_STOP_DISTANCE = 450 # driving: enemy closer than this (mm, centre to centre) ...
ENEMY_AHEAD_ANGLE = 50 # ... and within this angle (deg) of our heading: stop
ENEMY_WAIT_TIME = 0.8 # still in the way after this long (s): drive around it
ENEMY_GIVE_UP_TIME = 4.0 # going for a pickup and no way around for this long: pick another
ATTACK_ENABLED = True # naturalist with nothing to plant/move: True = grab and push
                      # the enemy robot, False = just stand still
ATTACK_GRAPPLE_DISTANCE = 300 # naturalist attack: grab the enemy robot at this
                              # distance (its centre is further back than a block's)
ATTACK_LOST_DISTANCE = 500 # enemy further than this while grabbed: it got away
ATTACK_RECHECK_TIME = 1.0 # while attacking, look for planting work this often (s)

# PID parameters
# Pid for turning speed
# ~ PID_TURN_KP = -2
# ~ PID_TURN_KI = 0
# ~ PID_TURN_KD = 0.2
# ~ PID_TURN_INT_MAX = 100

# Obračanje na mestu in zavijanje med vožnjo naravnost
PID_TURN_KP = -4.0 / GEAR_RATIO        # rotating in place
PID_FWD_TURN_KP = -5.0 / GEAR_RATIO    # steering while driving forward (needs to be strong
                          # enough to actually curve at full speed)
PID_TURN_KI = -0.5 / GEAR_RATIO
PID_TURN_KD = 0.0
PID_TURN_INT_MAX = 100 / GEAR_RATIO

# Pid for going forward
PID_STRAIGHT_KP = 10 / GEAR_RATIO
PID_STRAIGHT_KI = 0
PID_STRAIGHT_KD = 3 / GEAR_RATIO
PID_STRAIGHT_INT_MAX = 100

# Robot configurations
MOTOR_LEFT_PORT = OUTPUT_C
MOTOR_RIGHT_PORT = OUTPUT_B
ROBOT_ID = '41'

SERVER_URL = "192.168.1.137:8088/game/"
GAME_ID = "eefe"

# For testing using odometry, will not be used in the actual setting 
DEBUG_PRINTS = False # status prints (every tick too); set False for matches,
                    # printing on the EV3 console is slow
DEBUG_TICK_INTERVAL = 0.5 # per-tick status line at most this often (s)
REQUEST_STOP_AFTER = 0.3 # server unreachable this long (s): stop the motors
UNIT_LEN = 2.208333333
ROBOT_WIDTH = 14.5 # width of the robot
ROBOT_LEN = 20 # length of the robot
WHEEL_DIAMETER_CM = 2.5 # diameter of the wheel
TRACK_WIDTH_CM = 9.5 # distance between wheels 
BOARD_WIDTH = 3500
BOARD_HEIGHT = 2500

IGNORE_PAUSE = False
IGNORE_TIMER = False
IGNORE_GAME_ON = False
