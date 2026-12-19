"""Actual physical causal movement, excluding initial settling and pure drift."""

import numpy as np
from measurements import inside


class BallMovement:
    def __init__(self):
        self.rest_since = None
        self.baseline = None
        self.previous = None
        self.contact_anchor = None
        self.robot_impulse = 0.0
        self.ever = False
        self.last = {}
        self.causal_modes = set()
        self.contact_armed = False

    def update(self, t, dt, center, speed, angular, robot_force, original=True, causal_paths=()):
        p = np.asarray(center, float)
        values = np.r_[t, dt, p, speed, angular, robot_force]
        if not np.isfinite(values).all() or dt <= 0:
            raise ValueError("Nonfinite physical ball movement sample")
        # Each path is two real contact-report edges on this physical substep,
        # not a nearby object, coincident motion, or an initialization displacement.
        indirect = 0.0
        modes = []
        for path in causal_paths:
            a = float(path["robot_intermediary_N"])
            b = float(path["intermediary_ball_N"])
            if not np.isfinite([a, b]).all() or min(a, b) < 0:
                raise ValueError("Invalid actual causal contact edge")
            if a > 0.1 and b > 0.1:
                indirect += min(a, b)
                modes.append("robot→" + str(path["intermediary"]) + "→ball")
        force = float(robot_force) + indirect
        # Initial continuous overlap is not an action. A contact-free sample
        # arms a later actual contact; the ball itself may still be rolling.
        if force <= 0.1:
            self.contact_armed = True
        calm = speed < 0.03 and angular < 0.1 and force < 0.1
        if self.baseline is None:
            self.rest_since = (t if self.rest_since is None else self.rest_since) if calm else None
            if self.rest_since is not None and t - self.rest_since >= 0.25 - 1e-9:
                self.baseline = p.copy()
        if self.contact_armed and self.previous is not None and force > 0.1:
            if self.contact_anchor is None:
                self.contact_anchor = (self.previous if self.previous is not None else p).copy()
            self.robot_impulse += max(0.0, force) * dt
            self.causal_modes.update(modes)
            if robot_force > 0.1:
                self.causal_modes.add("robot→ball")
        distance = (
            0.0
            if self.contact_anchor is None
            else float(np.linalg.norm(p[:2] - self.contact_anchor[:2]))
        )
        # Rest is diagnostic, not a task prerequisite. The causal anchor starts
        # at actual robot contact, so all preceding natural drift is excluded.
        self.ever |= bool(original and self.robot_impulse >= 0.001 and distance >= 0.03)
        self.previous = p.copy()
        self.last = dict(
            ball_movement_baseline_ready=self.baseline is not None,
            ball_movement_postsettle_robot_impulse_Ns=self.robot_impulse,
            ball_movement_since_actual_contact_xy_m=distance,
            ball_actual_robot_movement=bool(self.ever and original),
            ball_movement_actual_contact_chains=sorted(self.causal_modes),
        )
        return self.last.copy()


def physical_sphere(w, name="basketball"):
    local = np.asarray(w.clouds[name].points)
    lo, hi = local.min(0), local.max(0)
    radii = (hi - lo) / 2
    if (
        not np.isfinite(radii).all()
        or min(radii) <= 0
        or not np.allclose(radii, radii.mean(), rtol=1e-4, atol=1e-6)
    ):
        raise ValueError("Original basketball sphere collider binding mismatch")
    center = w.state(name)[:3] + w.R(name) @ ((lo + hi) / 2)
    return center, float(radii.mean())


class BookPlacement:
    LOW = np.array([0.0225, -0.146, -0.066])
    HIGH = np.array([0.3945, 0.150, 0.090])

    def __init__(self):
        self.robot_contact_seen = False
        self.open_seen = False
        self.entry = False
        self.unsupported_anchor = None
        self.unsafe = False

    def update(self, center, local, drawer_q, robot_force, support_force, original=True):
        local = np.asarray(local)
        center = np.asarray(center)
        minz = float(local[:, 2].min())
        self.robot_contact_seen |= bool(robot_force > 0.1)
        self.open_seen |= bool(drawer_q > 0.10)
        overlaps_mouth = bool(
            np.all(local[:, :2].max(0) >= self.LOW[:2])
            and np.all(local[:, :2].min(0) <= self.HIGH[:2])
        )
        legal_open_mouth = bool(
            drawer_q > 0.10
            and overlaps_mouth
            and minz <= self.HIGH[2] + 0.25
            and local[:, 2].max() >= self.LOW[2]
        )
        if (
            original
            and self.open_seen
            and self.robot_contact_seen
            and inside(local, self.LOW, self.HIGH, 0.001)
        ):
            self.entry = True
        if (
            minz > self.HIGH[2] + 0.005
            or local[:, 0].max() < self.LOW[0]
            or local[:, 0].min() > self.HIGH[0]
            or local[:, 1].max() < self.LOW[1]
            or local[:, 1].min() > self.HIGH[1]
        ):
            self.entry = False
        # A book sliding/falling through the real open mouth into its cavity
        # is a legal placement, not a compulsory continuous hand grasp.
        controlled_path = robot_force > 0.1 or support_force > 0.1 or legal_open_mouth
        if controlled_path:
            self.unsupported_anchor = None
        elif self.robot_contact_seen:
            if self.unsupported_anchor is None:
                self.unsupported_anchor = center.copy()
            elif np.linalg.norm(center - self.unsupported_anchor) > 0.02:
                self.unsafe = True
        return dict(
            book_actual_robot_interaction=self.robot_contact_seen,
            book_current_mouth_entry=self.entry,
            book_in_target=bool(
                original and self.entry and inside(local, self.LOW, self.HIGH, 0.001)
            ),
            book_thrown_or_dropped=self.unsafe,
            book_current_legal_open_mouth_path=legal_open_mouth,
        )


def classroom_facts(w, drawer, joint, movement, placement):
    center, radius = physical_sphere(w)
    state = w.state("basketball")
    paths = []
    for name in ("target_chair", "book"):
        paths.append(
            dict(
                intermediary=name,
                robot_intermediary_N=w.robot_contact(name),
                intermediary_ball_N=w.objcontact(name, w.selector("basketball")),
            )
        )
    facts = movement.update(
        w.t,
        w.dt,
        center,
        np.linalg.norm(state[7:10]),
        np.linalg.norm(state[10:13]),
        w.robot_contact("basketball"),
        w.original("basketball"),
        causal_paths=paths,
    )
    lo, hi = w.mark_bounds("outside_assembly")
    facts.update(
        ball_original=w.original("basketball"),
        ball_in_goal=bool(np.all(center[:2] - radius >= lo) and np.all(center[:2] + radius <= hi)),
        body_in_goal=inside(w.points("robot")[:, :2], lo, hi),
    )
    local = (w.points("book") - w.state(drawer)[:3]) @ w.R(drawer)
    support = w.objcontact("book", w.selector(drawer), True)
    facts.update(
        placement.update(
            w.state("book")[:3],
            local,
            joint["q"],
            w.robot_contact("book"),
            support + w.objcontact("book", "/target_desk/", True),
            w.original("book"),
        )
    )
    furniture = (
        "/target_chair/",
        "/target_desk/",
        "/desk_drawers_h01/",
        "/wall_",
        "/exit_partition_",
    )
    facts.update(
        book_original=w.original("book"),
        book_target_support_N=support,
        book_penetrating=w.contacts.penetration("/book/", w.selector(drawer), 0.002),
        drawer_closed=abs(joint["q"]) < 0.003 and joint["pivot_error_m"] < 0.002,
        furniture_penetration=w.contacts.penetration(("/book/", "/basketball/"), furniture, 0.002),
    )
    return facts
