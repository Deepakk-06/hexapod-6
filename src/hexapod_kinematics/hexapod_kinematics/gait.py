"""Walking patterns.

tripod: 3 legs step while the other 3 push. Fast.
wave:   one leg steps at a time. Slow but very stable.
"""
from math import pi, sin

TRIPOD_FIRST = ('LF', 'LR', 'RM')
WAVE_ORDER = ['RR', 'RM', 'RF', 'LF', 'LM', 'LR']


def smootherstep(t):
    """Goes 0 to 1, starting and stopping gently so the feet don't slam."""
    t = max(0.0, min(1.0, t))
    return t**3 * (t * (t * 6 - 15) + 10)


def step_timing(gait, leg, duty_factor):
    """When this leg lifts, and for how long (both as a fraction of a cycle)."""
    if gait == 'tripod':
        start = 0.0 if leg in TRIPOD_FIRST else 0.5
        return start, max(0.05, min(0.5, duty_factor))
    if gait == 'wave':
        return WAVE_ORDER.index(leg) / 6, 1 / 6
    raise ValueError(f'unknown gait: {gait}')


def stride_for_speed(gait, speed, period, duty_factor=0.5):
    """How far to move per step to reach this speed."""
    if gait == 'tripod':
        # the two groups take turns pushing, so there are two pushes per cycle
        swing_time = step_timing(gait, 'LF', duty_factor)[1]
        return speed * period * (1 - swing_time)
    return speed * period


def foot_offset(gait, leg, phase, stride_x, stride_y, stride_yaw,
                lift_height, neutral, duty_factor=0.5):
    """How far the foot should be from its standing position right now.

    phase goes 0 to 1 over one full cycle. Strides are per cycle, in mm and
    radians. A duty_factor under 0.5 keeps tripod feet on the ground longer.
    """
    start, swing_time = step_timing(gait, leg, duty_factor)
    phase = (phase - start) % 1.0

    if phase < swing_time:  # foot in the air, moving forward
        t = smootherstep(phase / swing_time)
        along = 2 * t - 1
        up = lift_height * sin(pi * t)
    else:                   # foot on the ground, pushing back
        t = smootherstep((phase - swing_time) / (1 - swing_time))
        along = 1 - 2 * t
        up = 0.0

    # turning moves each foot along a circle around the body center
    x, y = neutral[0], neutral[1]
    return (0.5 * along * (stride_x - stride_yaw * y),
            0.5 * along * (stride_y + stride_yaw * x),
            up)
