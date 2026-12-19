"""H03 physical measurements for the shared chair and both ledges."""

import numpy as np
from native_facts import NativeFacts


class HighCleanupFacts(NativeFacts):
    TASKS = {"H03"}

    def __init__(self, *args, **kwargs):
        super().__init__(*args, **kwargs)
        self.weight = float(self.env.scene["robot"].root_physx_view.get_masses().sum()) * 9.81
        self.chair_weight = (
            float(self.env.scene["shared_chair"].root_physx_view.get_masses().sum()) * 9.81
        )
        self.last_touch = {}
        self.cleared = set()
        if sum(o["name"] == "shared_chair" for o in self.scene["objects"]) != 1:
            raise ValueError("Exactly one shared chair required")

    def read_H03(self):
        w = self.w
        chair = "shared_chair"
        center = w.state(chair)[:2]
        seat = w.selector(chair) + "chair_assembly/col_9"
        feet = [
            self.avg(side + "_chair_load", w.contact(side + "_ankle_roll_link", seat, True))
            for side in ("left", "right")
        ]
        floor = self.avg("chair_floor_load", w.objcontact(chair, w.ground(), True))
        supported = (
            min(feet) > 0.05 * self.weight
            and sum(feet) > 0.5 * self.weight
            and floor > self.chair_weight + 0.5 * self.weight
            and w.R(chair)[2, 2] > 0.85
        )
        facts = {"feet_chair_N": sum(feet), "chair_floor_N": floor}
        for site in ("A", "B"):
            lo, hi = w.mark_bounds("work_zone_" + site)
            in_zone = bool(np.all(center >= lo) and np.all(center <= hi) and w.original(chair))
            mounted = in_zone and supported
            obj = "debris_" + site
            hand_force = w.hand_contact(obj)
            if mounted and hand_force > 0.1:
                self.last_touch[site] = w.t
            shelf = "/high_ledge_" + site + "/"
            shelf_force = w.objcontact(obj, shelf, True)
            initial = w.initial[obj][:3]
            state = w.state(obj)
            # A genuine hand operation while supported must precede the fall.
            # A falling object need not remain in contact with the hand.
            cleared = (
                site in self.last_touch
                and w.t - self.last_touch[site] <= 3.0
                and w.original(obj)
                and state[2] < initial[2] - 0.10
                and shelf_force < 0.05
            )
            if cleared:
                self.cleared.add(site)
            facts.update(
                {
                    site + "_chair_in_zone": in_zone,
                    site + "_feet_chair_supported": mounted,
                    site + "_hand_cleared": site in self.cleared,
                    site + "_hand_contact_N": hand_force,
                    site + "_ledge_contact_N": shelf_force,
                    site + "_trash_height_m": float(state[2]),
                }
            )
        ground = [
            self.avg(side + "_ground_load", w.contact(side + "_ankle_roll_link", w.ground(), True))
            for side in ("left", "right")
        ]
        facts["ground_standing"] = bool(
            min(ground) > 0.05 * self.weight
            and sum(ground) > 0.7 * self.weight
            and w.R("robot")[2, 2] > 0.90
            and w.stationary("robot")
        )
        return facts
