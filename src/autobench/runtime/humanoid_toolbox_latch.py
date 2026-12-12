"""Measured-angle equivalent of the compact E04 rigid clasp catch.

This is the exact branch logic run inline by humanoid_toolbox_isaac.py.
It returns a requested hinge-limit change; the caller applies it to the actual
lid joint. It never writes joint state, disables contacts, or drives the lid.
"""


def catch_update(lid_angle, clasp_angles, previous=None, lid_max=1.919862):
    angles = list(clasp_angles)
    if not angles:
        raise ValueError('At least one actual clasp angle is required')
    locked = previous
    if all(q > .35 for q in angles):
        locked = False
    elif any(q < .12 for q in angles) and abs(lid_angle) < .010:
        locked = True
    elif locked is None:
        locked = False
    limits = ([0., .004] if locked else [0., lid_max]) if locked != previous else None
    return locked, limits
