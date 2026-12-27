"""Robot dimensions. Lengths in mm, angles in radians.

Body frame: x forward, y left, z up.
"""
from math import radians

L1_COXA = 45.0
L2_FEMUR = 77.1
L3_TIBIA = 115.6

# L/R = left/right, F/M/R = front/middle/rear
LEG_NAMES = ['LF', 'LM', 'LR', 'RR', 'RM', 'RF']
JOINT_NAMES = ['coxa', 'femur', 'tibia']

# x, y, z of the coxa joint, and the direction the leg points
LEG_MOUNTS = {
    'LF': (104.63,  50.63, 16.55, radians(45)),
    'LM': (11.33,   73.54, 16.55, radians(90)),
    'LR': (-82.13,  50.98, 16.55, radians(135)),
    'RF': (104.63, -50.62, 16.55, radians(-45)),
    'RM': (11.33,  -73.53, 16.55, radians(-90)),
    'RR': (-82.13, -50.98, 16.55, radians(-135)),
}

# default standing pose
DEFAULT_STANCE_RADIUS = 130.0  # coxa joint to foot, sideways
DEFAULT_STANCE_HEIGHT = 90.0   # coxa joint to ground

SERVO_IDS = {
    'LF': {'coxa': 1,  'femur': 3,  'tibia': 2},
    'LM': {'coxa': 4,  'femur': 6,  'tibia': 5},
    'LR': {'coxa': 7,  'femur': 9,  'tibia': 8},
    'RR': {'coxa': 10, 'femur': 12, 'tibia': 11},
    'RM': {'coxa': 13, 'femur': 15, 'tibia': 14},
    'RF': {'coxa': 16, 'femur': 18, 'tibia': 17},
}
