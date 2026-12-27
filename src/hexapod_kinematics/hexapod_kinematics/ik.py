"""Leg kinematics: foot position <-> joint angles.

Leg frame: origin at the coxa joint, x outward, y sideways, z up.

coxa:  0 = straight out
femur: 0 = horizontal, positive = up
tibia: 0 = leg straight, positive = knee bent
"""
from math import acos, atan2, cos, hypot, pi, sin

from hexapod_kinematics.geometry import L1_COXA, L2_FEMUR, L3_TIBIA


def clamp(value, low, high):
    return max(low, min(high, value))


def leg_ik(x, y, z):
    """Foot position to (coxa, femur, tibia). Out of reach = closest point."""
    coxa = atan2(y, x)

    # the femur and tibia form a triangle with the line from hip to foot
    reach = hypot(x, y) - L1_COXA
    dist = hypot(reach, z)
    dist = clamp(dist, abs(L2_FEMUR - L3_TIBIA) + 1e-6, L2_FEMUR + L3_TIBIA - 1e-6)

    # law of cosines
    knee = acos(clamp(
        (L2_FEMUR**2 + L3_TIBIA**2 - dist**2) / (2 * L2_FEMUR * L3_TIBIA), -1, 1))
    hip = acos(clamp(
        (L2_FEMUR**2 + dist**2 - L3_TIBIA**2) / (2 * L2_FEMUR * dist), -1, 1))

    return coxa, atan2(z, reach) + hip, pi - knee


def leg_fk(coxa, femur, tibia):
    """Joint angles to foot position."""
    shin = femur - tibia
    reach = L1_COXA + L2_FEMUR * cos(femur) + L3_TIBIA * cos(shin)
    z = L2_FEMUR * sin(femur) + L3_TIBIA * sin(shin)
    return reach * cos(coxa), reach * sin(coxa), z


def body_to_leg(point, mount):
    """Body frame to leg frame. mount is an entry from LEG_MOUNTS."""
    mx, my, mz, yaw = mount
    dx, dy = point[0] - mx, point[1] - my
    return (dx * cos(yaw) + dy * sin(yaw),
            -dx * sin(yaw) + dy * cos(yaw),
            point[2] - mz)


def leg_to_body(point, mount):
    x, y, z = point
    mx, my, mz, yaw = mount
    return (mx + x * cos(yaw) - y * sin(yaw),
            my + x * sin(yaw) + y * cos(yaw),
            mz + z)
