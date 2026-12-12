# Connect a controller to HumaDojo

With a compatible external simulation environment, `humadojo/run.py` creates the task scene, resets the robot, obtains physical measurements and evaluates each control step. Your policy supplies the robot's joint efforts.

```python
import numpy as np

def act(observation):
    # Replace with your policy. Zero effort only checks the connection.
    return np.zeros(len(observation["joint_names"]), dtype=np.float32)
```

Set `HUMAFORGE_SIM_PYTHON` to your simulator Python executable, then run:

```bash
bash scripts/run_sim.sh --task C04 --controller my_policy.py \
  --headless --steps 1000 --out workspace/my_c04_run
```

`observation` contains the public instruction, RGB image, ordered joint names, joint positions/velocities, and robot base position/orientation. It does not contain the private task success conditions or object-state measurement dictionary. Actions are a one-dimensional finite array in the given joint order. They are native joint efforts (torques for revolute joints), not position targets. Check `run_result.json` for the actual joint order and physics timestep. Your low-level controller is responsible for balance, motion and manipulation.

Each output directory contains `run_result.json` and a `scoring` directory with physical-fact and scoring records. Failed launches produce `run_error.txt`. Use a new output directory for each episode. The default zero-effort entry is a smoke test; it will not complete tasks.

## Measurements and scoring

`humadojo/evaluation/runtime.py` reads native simulator state and calls the process scorer in `engine.py`. The task rules are in `rules.py`. Contact reports, passive mechanisms, observation history and U04 cloth/laptop/washer readers are connected in `humadojo/environment.py`.

U04 uses native deformable mesh vertices, rigid-body contacts, joint state and triangle/collider geometry. Garment/hand proximity and penetration are geometric measurements; they are not cloth contact-force measurements. The reader also tracks cloth carry history and release conditions.

For offline replay:

```bash
.venvs/core/bin/python humadojo/evaluate.py replay C04 physical_measurements.jsonl --out result.json
```

The independent evaluator in `evaluation/scorer.py` accepts a scoped-evidence trace and configuration. Its schema differs from the process scorer's physical-fact schema; consult `evaluation/README.md` before using it.
