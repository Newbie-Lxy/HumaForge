"""Portable robot models for task authoring, visualization and native MuJoCo use."""
from pathlib import Path
import json, os

class RobotCatalog:
    def __init__(self, root=None):
        self.root = Path(root or os.environ.get("HUMAFORGE_ROBOT_ROOT") or Path(__file__).resolve().parents[2] / "robots").resolve()
        self.entries = {r["id"]: r for r in json.loads((self.root / "catalog.json").read_text())["robots"]}

    def list(self, morphology=None):
        return [dict(r) for r in self.entries.values() if morphology is None or r["morphology"] == morphology]

    def path(self, robot_id, format="mjcf"):
        if format not in ("mjcf", "usd"):
            raise ValueError("format must be mjcf or usd")
        path = (self.root / self.entries[robot_id][format]).resolve()
        if not path.is_relative_to(self.root) or not path.is_file():
            raise FileNotFoundError(path)
        return path

    def load(self, robot_id):
        import mujoco
        model = mujoco.MjModel.from_xml_path(str(self.path(robot_id)))
        options = self.entries[robot_id].get("simulation_options", {})
        enums = {"integrator": mujoco.mjtIntegrator, "solver": mujoco.mjtSolver, "cone": mujoco.mjtCone}
        prefixes = {"integrator": "mjINT_", "solver": "mjSOL_", "cone": "mjCONE_"}
        for key, value in options.items():
            if key in enums:
                value = getattr(enums[key], prefixes[key] + value.upper())
            setattr(model.opt, key, value)
        data = mujoco.MjData(model)
        self.reset(model, data)
        return model, data

    @staticmethod
    def reset(model, data):
        import mujoco
        if model.nkey:
            mujoco.mj_resetDataKeyframe(model, data, 0)
        else:
            mujoco.mj_resetData(model, data)
        mujoco.mj_forward(model, data)

    @staticmethod
    def step(model, data, control, steps=1):
        import mujoco
        import numpy as np
        control = np.asarray(control, dtype=float)
        if control.shape != (model.nu,) or not np.all(np.isfinite(control)):
            raise ValueError(f"Expected {model.nu} finite native actuator controls")
        if not isinstance(steps, int) or steps < 1:
            raise ValueError("steps must be a positive integer")
        data.ctrl[:] = control
        mujoco.mj_step(model, data, nstep=steps)
        return {"qpos": data.qpos.copy(), "qvel": data.qvel.copy(), "time": float(data.time)}
