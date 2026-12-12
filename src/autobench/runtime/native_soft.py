"""Common RoboLab runtime facade with explicit full initial-scene reset."""
import time


class NativeSoftRuntime:
    def __init__(self, kind, asset=None, device="cuda:0", seed=19, isosurface=False, mode="grasp_fold"):
        self.configuration = dict(kind=kind, asset=asset, device=device, seed=seed,
                                  isosurface=isosurface, mode=mode)
        self.env = self.asset = None
        self.last_reset_seconds = None
        self._reset_boundary = None
        self.load()

    def load(self):
        if self.env is not None:
            raise RuntimeError("Runtime already loaded")
        from .native_soft_task import create
        self.env, self.asset = create(**self.configuration)
        # Establish a deterministic physics boundary after RoboLab has built
        # and reset the scene.  A native surface can acquire a small transient
        # velocity while the manager initializes its tensor view; treating that
        # transient as part of the episode makes a full reconstruction reset
        # compare different initial conditions.  We explicitly write only the
        # authored initial mesh and zero velocity once at this boundary.  This
        # is a reset normalization, not a runtime freeze or a contact
        # attachment, and the solver remains authoritative after the first
        # simulation step.
        if hasattr(self.asset, "initial") and hasattr(self.asset, "set_state"):
            import numpy as np
            self.env.sim._disable_app_control_on_stop_handle = True
            self.env.sim.stop()
            self.asset.set_state(self.asset.initial, np.zeros_like(self.asset.initial))
            # Tensor writes are asynchronous on the CUDA backend.  Complete
            # the write before the first public read so the recorded episode
            # boundary and a later reconstructed boundary observe the same
            # nodal state.
            try:
                import torch
                if self.asset.device.type == "cuda":
                    torch.cuda.synchronize(self.asset.device)
            except Exception:
                pass
            # Capture the exact write-confirmed boundary while the timeline is
            # stopped.  Subsequent solver startup transients are reported
            # separately and are never mistaken for a different authored
            # reset state.
            self._reset_boundary = self.get_state()
            self.env.sim.play()
        return self

    def reset_boundary_state(self):
        """Return the write-confirmed initial state at the reset boundary."""
        if self._reset_boundary is None:
            raise RuntimeError("Reset boundary has not been initialized")
        import copy
        return copy.deepcopy(self._reset_boundary)

    def step(self, action):
        return self.env.step(action)

    def get_state(self):
        robot = self.env.scene["robot"]
        return {"asset": self.asset.read(),
                "robot_joint_positions": robot.data.joint_pos.detach().cpu().numpy().copy(),
                "robot_joint_velocities": robot.data.joint_vel.detach().cpu().numpy().copy(),
                "contact_forces": None,
                "contact_force_support": "No particle/deformable contact report in this backend"}

    def observe(self, privileged=False):
        obs = self.env.observation_manager.compute()
        if privileged:
            return {"policy_observation": obs, "privileged_state": self.get_state()}
        return obs

    def render(self):
        self.asset.read()
        self.env.sim.render()
        camera = self.env.scene["inspection_camera"]
        camera.update(self.env.step_dt, force_recompute=True)
        return camera.data.output["rgb"].detach().cpu().numpy().copy()

    def reset(self):
        """Recreate the initial scene, robot, solver views and sensors.

        This does not restore an arbitrary in-contact solver snapshot.
        """
        import omni.usd
        start = time.monotonic()
        # Keep the isosurface-required Fabric extension state stable across
        # scene replacement. Disable/enable/disable between episodes can leave
        # RTX annotators attached to stale synthetic-data graphs in 5.1.
        restore_fabric = None
        if self.configuration["kind"] == "fluid" and self.configuration["isosurface"]:
            restore_fabric = self.asset.fabric_was_enabled
            self.asset.fabric_was_enabled = False
        self.close()
        omni.usd.get_context().new_stage()
        self.load()
        if restore_fabric is not None:
            self.asset.fabric_was_enabled = restore_fabric
        self.last_reset_seconds = time.monotonic()-start
        return self.observe()

    def close(self):
        if self.env is not None:
            self.env.sim._disable_app_control_on_stop_handle = True
            # A caller may retain old robot/camera objects across reset. Remove
            # their PLAY callbacks now so they cannot initialize again in the
            # replacement stage and steal its render-product subscriptions.
            for collection in (self.env.scene.sensors, self.env.scene.articulations,
                               self.env.scene.rigid_objects):
                for component in collection.values():
                    component._clear_callbacks()
            # Lab 2.3.2 Camera.__del__ detaches lazily. A caller may still hold
            # the old camera while the next scene reuses its render-product
            # path; detach now and clear that old registry to prevent a delayed
            # destructor from detaching the new scene's annotator.
            for sensor in self.env.scene.sensors.values():
                registry = getattr(sensor, "_rep_registry", None)
                if registry is not None:
                    for annotators in registry.values():
                        for annotator, product in zip(annotators, sensor._render_product_paths):
                            annotator.detach([product])
                    registry.clear()
            # Particle authoring must not see a playing timeline while the
            # replacement scene is partial.
            self.env.sim.stop()
            self.asset.close()
            self.env.close()
            self.env = self.asset = None
