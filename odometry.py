#!/usr/bin/env python3
import math
from ev3dev2.motor import LargeMotor
from config import ROBOT_ID  # Ensure ROBOT_ID is defined in your config

class RobotOdometry:
    def __init__(self, left_motor_port, right_motor_port, wheel_diameter, track_width):
        """
        Initializes robot odometry for ev3dev2.
        
        :param left_motor_port: Port for the left motor (e.g., OUTPUT_B)
        :param right_motor_port: Port for the right motor (e.g., OUTPUT_C)
        :param wheel_diameter: Wheel diameter in centimeters (cm)
        :param track_width: Distance between the two wheels in centimeters (cm)
        """
        self.left_motor = LargeMotor(left_motor_port)
        self.right_motor = LargeMotor(right_motor_port)
        
        # Physical dimensions (must be in the same unit, e.g., cm)
        self.wheel_circ = wheel_diameter * math.pi
        self.track_width = track_width
        
        # Robot Position State
        self.x = 0.0          # cm
        self.y = 0.0          # cm
        self.theta = 0.0      # Radians (accumulated)
        self.theta_deg = 0.0  # Degrees (-180 to 180)
        
        # Track previous encoder counts (in degrees)
        self.prev_left_enc = self.left_motor.position
        self.prev_right_enc = self.right_motor.position

    def request(self):
        """
        Call this loop frequently to update X, Y, and Theta coordinates.
        Returns the exact dictionary structure required by your program.
        """
        current_left_enc = self.left_motor.position
        current_right_enc = self.right_motor.position
        
        # 1. Calculate how many degrees each motor turned since last check
        d_left_deg = current_left_enc - self.prev_left_enc
        d_right_deg = current_right_enc - self.prev_right_enc
        
        self.prev_left_enc = current_left_enc
        self.prev_right_enc = current_right_enc
        
        # 2. Convert encoder degrees to linear distance traveled by each wheel (in cm)
        d_left = (d_left_deg / 360.0) * self.wheel_circ
        d_right = (d_right_deg / 360.0) * self.wheel_circ
        
        # 3. Calculate distance traveled by the center and change in angle
        d_center = (d_left + d_right) / 2.0
        
        # NOTE: If your robot turns right but theta decreases, swap to: (d_left - d_right)
        d_theta = (d_right - d_left) / self.track_width
        
        theta_old = self.theta
        
        # 4. Update total heading (radians) and normalize theta to [-pi, pi]
        self.theta += d_theta
        self.theta = math.atan2(math.sin(self.theta), math.cos(self.theta))
        
        # 5. Derive normalized heading in degrees (-180 to 180)
        self.theta_deg = math.degrees(self.theta)
        
        # 6. Update X and Y position using accurate arc/chord (midpoint) approximation
        if abs(d_theta) < 1e-6:
            # Straight line movement
            self.x += d_center * math.sin(self.theta)
            self.y += d_center * math.cos(self.theta)
        else:
            # Curved movement (Arc/Chord approximation for drastic turns/waypoints)
            theta_mid = theta_old + (d_theta / 2.0)
            chord_length = 2.0 * (d_center / d_theta) * math.sin(d_theta / 2.0)
            
            self.x += chord_length * math.sin(theta_mid)
            self.y += chord_length * math.cos(theta_mid)
        
        # 7. Return dictionary matching your system's expected format
        return {
            'robots' : {
                ROBOT_ID : {
                    'position' : {
                        'x' : self.x,
                        'y' : self.y
                    },
                    'dir' : self.theta_deg
                }
            }
        }
