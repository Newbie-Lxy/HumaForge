"""Measured pin-driven equivalent latch for the J02 A-frame ladder.

No pose or joint-state writes are performed. The visible captive pin controls
actual PhysX hinge limits. Detailed pin/lug contact is replaced by this declared
constraint mechanism. Call after updating articulation state, before each step.
"""
from dataclasses import dataclass
import math


@dataclass
class LadderLock:
    hinge_name: str = "joint_rear_hinge"
    pin_name: str = "joint_lock_slide"
    withdraw_m: float = .0135
    insert_m: float = .006
    open_tolerance_rad: float = .010
    locked: bool | None = None

    def reset(self):
        """Forget latch history only when the caller explicitly resets a trial."""
        self.locked = None

    def transition(self, hinge_rad: float, pin_m: float):
        """Return changed physical limits, or None when no update is required."""
        if not math.isfinite(hinge_rad) or not math.isfinite(pin_m):
            raise ValueError("Nonfinite measured ladder joint state")
        target = self.locked
        if pin_m > self.withdraw_m:
            target = False
        elif pin_m < self.insert_m and abs(hinge_rad) < self.open_tolerance_rad:
            target = True
        elif target is None:
            target = False
        if target == self.locked:
            return None
        self.locked = target
        return (0., .002) if target else (0., .52)

    def update(self, articulation, env_id=0):
        """Update one articulation/environment; supports the public IsaacLab API."""
        import torch
        hinge = articulation.joint_names.index(self.hinge_name)
        pin = articulation.joint_names.index(self.pin_name)
        limits = self.transition(
            float(articulation.data.joint_pos[env_id, hinge]),
            float(articulation.data.joint_pos[env_id, pin]))
        if limits is not None:
            device = articulation.data.joint_pos.device
            articulation.write_joint_position_limit_to_sim(
                torch.tensor([[limits]], device=device),
                joint_ids=[hinge], env_ids=torch.tensor([env_id], device=device))
        return self.locked
