"""Position-derived equivalent latch for the photo-conditioned platform ladder.

The red tab is a real revolute body. Its measured rotation releases the actual
platform joint limit; the native coupled rear frame and treads then follow that
joint. This approximates the hidden catch contact, not the folding kinematics.
No pose or joint-state writes are used for operation.
"""
from dataclasses import dataclass
import math


@dataclass
class PlatformLatch:
    platform_name: str = "joint_platform_hinge"
    release_name: str = "joint_release_hinge"
    fold_travel_rad: float = 1.26
    release_rad: float = .30
    engage_rad: float = .08
    deployed_tolerance_rad: float = .012
    locked: bool | None = None

    def reset(self):
        self.locked = None

    def transition(self, platform_rad, release_rad):
        if not all(math.isfinite(x) for x in (platform_rad, release_rad)):
            raise ValueError("Nonfinite measured platform ladder joint state")
        state = self.locked
        if release_rad >= self.release_rad:
            state = False
        elif release_rad <= self.engage_rad and abs(platform_rad) <= self.deployed_tolerance_rad:
            state = True
        elif state is None:
            state = False
        if state == self.locked:
            return None
        self.locked = state
        return (0., .002) if state else (0., self.fold_travel_rad)

    def update(self, articulation, env_id=0):
        import torch
        pi = articulation.joint_names.index(self.platform_name)
        ri = articulation.joint_names.index(self.release_name)
        limits = self.transition(
            float(articulation.data.joint_pos[env_id, pi]),
            float(articulation.data.joint_pos[env_id, ri]))
        if limits is not None:
            device = articulation.data.joint_pos.device
            articulation.write_joint_position_limit_to_sim(
                torch.tensor([[limits]], device=device), joint_ids=[pi],
                env_ids=torch.tensor([env_id], device=device))
        return self.locked
