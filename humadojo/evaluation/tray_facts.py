"""Private original-mesh tray facts; no object facts enter controller tools."""

import numpy as np


def inside_tray(points_world, tray_state, tray_rotation):
    p = (np.asarray(points_world) - np.asarray(tray_state)[:3]) @ tray_rotation
    return bool(np.all(np.abs(p[:, 0]) <= 0.256) and np.all(np.abs(p[:, 1]) <= 0.171))


def read_tray_facts(w):
    f = {}
    penetration = []
    from pxr import Usd, UsdGeom

    prim = w.env.sim.stage.GetPrimAtPath("/World/envs/env_0/storage_tray")
    if not prim:
        raise ValueError("Missing original static tray")
    T = np.array(UsdGeom.Xformable(prim).ComputeLocalToWorldTransform(Usd.TimeCode.Default())).T
    tray = T[:3, 3]
    R = T[:3, :3]
    if not np.allclose(R.T @ R, np.eye(3), atol=1e-6):
        raise ValueError("Unexpected tray scale or non-rigid transform")
    for i in range(3):
        name = "domino_" + str(i)
        prefix = "tray_domino" + str(i) + "_"
        touch = float(w.robot_contact(name))
        hand = float(w.hand_contact(name))
        manipulated = w.ever(
            name + "_crouched_hand_operation", hand > 0.1 and float(w.state("robot")[2]) <= 0.65
        )
        bad = bool(
            w.contacts.penetration(
                "/" + name + "/",
                ("/storage_tray/",) + tuple("/domino_" + str(j) + "/" for j in range(3) if j != i),
                0.002,
            )
        )
        penetration.append(bad)
        f.update(
            {
                prefix + "original": bool(w.original(name)),
                prefix + "crouched_hand_operation": bool(manipulated),
                prefix + "inside": inside_tray(w.points(name), tray, R),
                prefix + "upright": bool(abs(w.R(name)[2, 0]) >= 0.98),
                prefix + "tray_N": float(w.objcontact(name, "/storage_tray/")),
                prefix + "robot_N": touch,
                prefix + "slow": bool(w.stationary(name)),
                prefix + "penetrating": bad,
            }
        )
    f["domino_penetration"] = any(penetration)
    return f
