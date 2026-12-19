"""Identity-preserving carrier collection and actual top-mouth bin traversal."""

import numpy as np
from native_facts import NativeFacts
from measurements import inside
from cavity import NativeCavity


class WasteFacts(NativeFacts):
    TASKS = {"C02", "H02"}

    def __init__(self, *a, **kw):
        super().__init__(*a, **kw)
        self.bin = NativeCavity(
            self.assets / "pedal_bin.usda",
            "body",
            lambda path: "tapered_hollow_shell" in path,
            [0, 0, 0.4],
            0.753,
        )
        self.prev = {}
        self.entered = {}
        if self.scene["task_id"] == "C02":
            from bin_geometry import ExactCollisionPoints, boundary

            self.names = self.scene["waste_names"]
            if self.names != ["carton", "bottle"]:
                raise ValueError("C02 requires the original carton and bottle")
            self.bin.planes = boundary(self.bin)
            self.exact = {
                n: ExactCollisionPoints(self.env, n, self.w.clouds[n].paths) for n in self.names
            }
            self.initial_bottom = {n: self.exact[n].world()[:, 2].min() for n in self.names}
        else:
            self.names = [f"waste_{i}" for i in range(4)]
            self.loaded = {}
            self.departed = {}
            self.brush = {}

    def read_C02(self):
        w = self.w
        foot_open = self.foot_opens_lid()
        facts = dict(
            bin_upright=w.R("pedal_bin")[2, 2] > 0.98,
            bin_tipped=w.R("pedal_bin")[2, 2] < 0.8,
            foot_holds_bin_open=foot_open,
        )
        for i, name in enumerate(self.names):
            points = self.exact[name].world()
            key = f"waste{i}"
            original = w.original(name)
            penetrating = w.contacts.penetration(
                w.selector(name), self.selector("pedal_bin", "body"), 0.002
            )
            lift = points[:, 2].min() - self.initial_bottom[name]
            lifted = (
                original
                and not penetrating
                and lift >= 0.025
                and w.hand_contact(name) > 0.05
                and w.objcontact(name, w.ground()) < 0.05
            )
            picked = w.ever(key + "_picked", w.held(key + "_lift", lifted, 0.1))
            local = self.local(points, "pedal_bin", "body")
            bottom = local[:, 2].min()
            if bottom >= 0.753:
                self.entered[name] = False
            elif self.prev.get(name, bottom) >= 0.753:
                self.entered[name] = bool(
                    picked and foot_open and inside(local[:, :2], [-0.225, -0.235], [0.225, 0.235])
                )
            self.prev[name] = bottom
            facts.update(
                {
                    key + "_original": original,
                    key + "_penetrating": penetrating,
                    key + "_picked_by_hand": picked,
                    key + "_pedal_entry": self.entered.get(name, False),
                    key + "_inside_bin": self.bin.contains(local),
                    key + "_robot_contact_N": w.robot_contact(name),
                }
            )
        return facts

    def foot_opens_lid(self):
        foot = self.force("pedal_bin", ("left_ankle_roll_link", "right_ankle_roll_link"), "pedal")
        return (
            foot > 0.1
            and self.q("pedal_bin", "pedal_hinge") > 0.10
            and self.q("pedal_bin", "lid_hinge") < -0.6
        )

    def read_H02(self):
        w = self.w
        c = "pan_bucket"
        lid = self.q("pedal_bin", "lid_hinge")
        footopen = self.foot_opens_lid()
        held = self.hand("pan_handle")
        carrier_valid = []
        f = {}
        direct = False
        kicked = False
        thrown = False
        for i, n in enumerate(self.names):
            key = f"waste{i}"
            p = self.local(w.points(n), c)
            inc = (
                inside(p[:, :2], [-0.1474, -0.158], [0.1474, 0.101], 0.002)
                and p[:, 2].min() >= -0.089
            )
            support = self.avg(n + "_carrier", w.objcontact(n, w.selector(c), True))
            inc = inc and support > 0.05
            hand = self.hand(n)
            if w.objcontact(n, "/long_brush/") > 0.05:
                self.brush[n] = w.t
            swept = n in self.brush and w.t - self.brush[n] < 1.5
            if inc and swept:
                self.loaded[n] = True
                self.departed[n] = False
            old = self.prev.get(n)
            bp = self.local(w.points(n), "pedal_bin", "body")
            lowest = bp[:, 2].min()
            inbin = self.bin.contains(bp)
            crossing = (
                old is not None
                and old["bottom"] >= 0.753
                and lowest < 0.753
                and inside(bp[:, :2], [-0.225, -0.235], [0.225, 0.235])
            )
            if old and old["carrier"] and not inc:
                self.departed[n] = bool(held and old["valid_load"])
            # Require the current load to leave the carrier with the carrier itself held,
            # then cross the open mouth; an earlier collection cannot authorize hand dump.
            if crossing:
                legitimate = bool(
                    self.loaded.get(n) and self.departed.get(n) and held and footopen and not hand
                )
                self.entered[n] = legitimate
                if not legitimate:
                    direct = True
            if lowest > 0.758:
                self.entered[n] = False
            self.prev[n] = dict(bottom=lowest, carrier=inc, valid_load=bool(self.loaded.get(n)))
            carrier_valid.append(inc)
            kick = w.objcontact(n, ("left_ankle_roll_link", "right_ankle_roll_link")) > 0.1
            kicked |= hand or kick
            support_any = (
                w.objcontact(n, w.ground() + ("/stair_", "/long_brush/", w.selector(c)), True)
                > 0.05
            )
            if (
                w.ever(n + "_disturbed", swept or kick or hand)
                and not support_any
                and np.linalg.norm(w.state(n)[7:10]) > 1.0
            ):
                thrown = True
            f.update(
                {
                    key + "_original": w.original(n),
                    key + "_penetrating": w.contacts.penetration(
                        w.selector(n), (w.selector(c), self.selector("pedal_bin", "body")), 0.002
                    ),
                    key + "_inside_dustpan": inc,
                    key + "_dustpan_N": support,
                    key + "_brush_impulse_to_carrier": swept or bool(self.loaded.get(n)),
                    key + "_current_load_to_bin_mouth_crossing": bool(self.entered.get(n)),
                    key + "_current_bin_entry_from_carrier": bool(self.entered.get(n)),
                    key + "_inside_bin": inbin,
                }
            )
        home = (
            w.in_mark("long_brush", "brush_return")
            and w.in_mark("pan_handle", "pan_return")
            and w.in_mark("pan_bucket", "pan_return")
        )
        tools = ["long_brush", "pan_handle", "pan_bucket"]
        if self.scene.get("tool_table_top_z_m") is not None:
            table_state = tool_table_state(w, float(self.scene["tool_table_top_z_m"]))
            home = home and table_state["tools_on_original_table"]
            f.update(table_state)
        lid_hand = self.force("pedal_bin", "/robot/", "lid") > 0.1
        lid_obj = (
            self.force("pedal_bin", tuple(w.selector(n) for n in self.names + [c]), "lid") > 0.1
        )
        f.update(
            carrier_hand_held=held,
            carrier_loaded=any(carrier_valid),
            foot_holds_bin_open=footopen,
            bin_upright=w.R("pedal_bin")[2, 2] > 0.98,
            bin_lid_closed=abs(lid) < 0.0873,
            tools_home=home and all(w.stationary(n) for n in tools),
            carrier_empty=not any(carrier_valid),
            hands_released=all(
                w.robot_contact(n) < 0.1 for n in tools + self.names + ["pedal_bin"]
            ),
            illegal_direct_dump=direct,
            hand_or_object_lid_open=(lid_hand or lid_obj) and abs(lid) > 0.1,
            bin_tipped=w.R("pedal_bin")[2, 2] < 0.8,
        )
        f.update(
            both_original_tools_carried=w.ever("brush_taken", self.hand("long_brush"))
            and w.ever("pan_taken", held),
            tools_at_cleanup_area=w.state("long_brush")[0] > 2 and w.state("pan_bucket")[0] > 2,
            robot_lower_landing=w.bounds("robot")[1][0] < 2.2,
            hand_pick_or_kick=kicked,
            thrown_down_stairs=thrown,
        )
        return f


def tool_table_state(w, top):
    table = "/h02_tool_table_top/"
    brush_support = w.objcontact("long_brush", table, True)
    pan_support = sum(w.objcontact(n, table, True) for n in ["pan_handle", "pan_bucket"])
    above = all(w.bounds(n)[0][2] >= top - 0.01 for n in ["long_brush", "pan_handle", "pan_bucket"])
    return dict(
        brush_table_support_N=brush_support,
        pan_table_support_N=pan_support,
        tools_on_original_table=bool(above and brush_support > 0.05 and pan_support > 0.05),
    )
