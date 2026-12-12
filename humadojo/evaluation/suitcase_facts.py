"""Read the free E05 handle, wheel axles and contacts under the optional-lock rule."""
import numpy as np
from native_facts import NativeFacts


class SuitcaseFacts(NativeFacts):
    def __init__(self, env, scene, assets, context=None):
        super().__init__(env, scene, assets, context)
        self.max_extension = self.q('suitcase', 'joint_handle_extension')
        self.start_xy = self.w.initial['suitcase'][:2].copy()
        lo, hi = self.w.mark_bounds('parking')
        self.route = (lo + hi) / 2 - self.start_xy

    def read_U01(self):
        w = self.w
        name = 'suitcase'
        ground = w.ground()
        hand = self.force(name, ('dex1_finger','dex3','caliper','wrist_tool','wrist_hook'), 'pull_handle')
        q = self.q(name, 'joint_handle_extension')
        self.max_extension = max(q, self.max_extension)
        rolling = []
        wheel_load = 0.
        for side in ('left', 'right'):
            body = side + '_wheel'
            load = self.avg(body, self.force(name, ground, body, True))
            wheel_load += load
            center_v = np.linalg.norm(self.state(name, body)[7:9])
            rim_v = .025 * abs(self.q(name, 'joint_' + side + '_axle', True))
            rolling.append(load > .05 and rim_v > .01 and
                           abs(rim_v - center_v) < max(.02, .4 * center_v))
        shell = self.avg('case', self.force(name, ground, 'case_body', True))
        speed = w.speed(name)
        xy = self.state(name)[:2]
        moving = speed['suitcase_speed_m_s'] > .03
        progress = (xy - self.start_xy) @ self.route / (self.route @ self.route)
        supported = wheel_load + shell > .1
        return dict(
            handle_pulled_up=hand > .1 and q >= .24,
            handle_pushed_down=hand > .1 and self.max_extension >= .24 and q <= .01,
            handle_fully_retracted=q <= .01, suitcase_full_in_goal=w.in_mark(name, 'parking'),
            suitcase_crossed_midplane=bool(progress >= .5),
            suitcase_rolling_by_handle=bool(hand > .1 and moving and all(rolling)),
            suitcase_supported=bool(supported), suitcase_robot_contact_N=w.robot_contact(name),
            continuous_air_carry=w.held('air_carry', moving and not supported, .2),
            shell_drag=w.held('shell_drag', moving and shell > .1 and not any(rolling), .2),
            handle_extension_m=q, handle_contact_N=hand, wheel_ground_N=wheel_load, **speed)
