from ev3dev2.motor import LargeMotor, OUTPUT_B, OUTPUT_C, OUTPUT_A, OUTPUT_D 

#### CONFIGURATIONS ####################################################

SPEED_MAX = 600 # Max allowed speed by any of the motors
SPEED_BASE_MAX = 500 # Max allowed speed when going forward. Set lower than 
                     # speed max to allow turning at this speed
                     
TOLERANCE = 100 # How close x and y should be to be at that point
ANGLE_TOLERANCE = 10 # how close to the angle we need to be to start
                      # moving forward
ANGLE_TOLERANCE_FORWARD = 20 # while driving forward, only stop and turn again
                             # when the angle error exceeds this (hysteresis)
GRAPPLE_DISTANCE = 250 # distance to the block at which we rotate and grab
GRAPPLE_RESET_TIMEOUT = 5 # seconds before reset_grapple gives up

# Game board parameters
NUM_CELLS_WIDTH = 7
NUM_CELLS_HEIGHT = 4
CELL_WIDTH = 10
CELL_HEIGHT = 10

# PID parameters
# Pid for turning speed
# ~ PID_TURN_KP = -2
# ~ PID_TURN_KI = 0
# ~ PID_TURN_KD = 0.2
# ~ PID_TURN_INT_MAX = 100

# Obračanje na mestu in zavijanje med vožnjo naravnost
PID_TURN_KP = -2.0
PID_TURN_KI = -0.5
PID_TURN_KD = 0.0
PID_TURN_INT_MAX = 100

# Pid for going forward
PID_STRAIGHT_KP = 10
PID_STRAIGHT_KI = 0
PID_STRAIGHT_KD = 3
PID_STRAIGHT_INT_MAX = 100

# Robot configurations
MOTOR_LEFT_PORT = OUTPUT_C
MOTOR_RIGHT_PORT = OUTPUT_B
ROBOT_ID = '41'

SERVER_URL = "192.168.1.137:8088/game/"
GAME_ID = "50bb"

# For testing using odometry, will not be used in the actual setting 
TEST_MODE = False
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
