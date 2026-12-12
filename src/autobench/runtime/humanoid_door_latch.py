"""Measured-state catch and native unitful resistance used by accepted B01.

Read actual joint states every step; apply returned angular limits only on a
catch transition. No operational pose or velocity writes belong to this law.
"""
import math


def catch_update(door_rad, latch_rad, previous):
    state = previous
    if latch_rad > .25:
        state = False
    elif latch_rad < .10 and abs(door_rad) < .010:
        state = True
    elif state is None:
        state = False
    return state, [0., .003] if state else [0., 1.919862]


def passive_effort(velocity_rad_s, mapping):
    return (-mapping['coulomb_Nm'] * math.tanh(
        velocity_rad_s / mapping['velocity_regularization_rad_s'])
        - mapping['viscous_Nms_rad'] * velocity_rad_s)
