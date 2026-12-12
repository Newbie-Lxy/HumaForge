"""Measured-state finite M6 thread approximation, never pose animation.

Only the source screws are connected by this compliant law. The cover remains
free and must be supported by its real steel catch and contacts. This is an
engineering adaptation of the E27 law, not inherited E27 validation.
"""
import math
from dataclasses import asdict
import numpy as np
import torch
from isaaclab.utils.math import quat_apply
from autobench.runtime.humanoid_lamp import E27Interface, ScrewSpec


class ServiceScrews:
    def __init__(self, env):
        self.items = []
        self.rotation = np.array([[1., 0., 0.], [0., 0., -1.], [0., 1., 0.]])
        self.spec = ScrewSpec(
            mouth_z=0., pitch_m=.001, turns=14., entry_depth_m=0.,
            capture_radius_m=.0003, capture_angle_rad=.04,
            capture_tolerance_m=.0002, recapture_clearance_m=.001,
            axial_stiffness=4000., radial_stiffness=4000.,
            linear_damping=1., tilt_stiffness=.05,
            angular_damping=.00001, detent_torque_nm=.003,
        )
        for i, (x, z) in enumerate([(-.375,.045),(.375,.045),(-.375,.605),(.375,.605)]):
            ob = env.scene['screw_' + str(i)]
            law = E27Interface(self.spec)
            law.engaged = True
            law.angle = 28 * math.pi
            law.previous_yaw = 0.
            com = ob.root_physx_view.get_coms()[0,:3].clone().to(ob.device)
            self.items.append(dict(ob=ob, law=law,
                mouth=np.array([2.4+x, 1.679, .55+z]), com=com,
                peak_force=0., peak_torque=0.))

    def step(self):
        R = self.rotation
        c = math.sqrt(.5)
        for item in self.items:
            ob, law = item['ob'], item['law']
            tr = ob.root_physx_view.get_transforms()
            q = tr[:,[6,3,4,5]]
            p = tr[0,:3].cpu().numpy()
            w,x,y,z = q[0].cpu().numpy()
            local_q = np.array([c*(w+x), c*(x-w), c*(y+z), c*(z-y)])
            vel = ob.root_physx_view.get_velocities()[0].cpu().numpy()
            offset = quat_apply(q, item['com'][None,:])[0].cpu().numpy()
            tip_velocity = vel[:3] - np.cross(vel[3:],offset)
            f,t = law.wrench(R.T@(p-item['mouth']), local_q,
                            R.T@tip_velocity, R.T@vel[3:])
            f = R@f
            t = R@t + np.cross(-offset,f)
            item['peak_force'] = max(item['peak_force'],float(np.linalg.norm(f)))
            item['peak_torque'] = max(item['peak_torque'],float(np.linalg.norm(t)))
            ob.instantaneous_wrench_composer.set_forces_and_torques(
                forces=torch.as_tensor(f.reshape(1,1,3),dtype=torch.float32,device=ob.device),
                torques=torch.as_tensor(t.reshape(1,1,3),dtype=torch.float32,device=ob.device),
                is_global=True)
            ob.write_data_to_sim()

    def receipt(self):
        return dict(interface='M6x1 engineering compliant helical host',
            parameters=asdict(self.spec), pose_velocity_writes=0,
            source='adapted E27Interface; M6 validation is separate',
            initial_thread_tip_depth_m=.014, host_bore_length_m=.008,
            cover_attachment=False, full_task_success=None,
            screws=[dict(state=i['law'].last,events=i['law'].events,
                         peak_force_N=i['peak_force'],peak_torque_Nm=i['peak_torque'])
                    for i in self.items])
