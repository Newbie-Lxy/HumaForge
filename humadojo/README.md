# HumaDojo: 30 humanoid tasks

This directory contains scene specifications, portable task assets, task instructions, physical readers, process scoring and the native G1 environment. The task catalog covers seven capability groups. See the [scoring guide](evaluation/README.md) for task criteria and replay compatibility.

## Inspect a task

```bash
.venvs/core/bin/python humadojo/evaluate.py list
.venvs/core/bin/python humadojo/evaluate.py contract C04
```

## Run and score

Set `HUMAFORGE_SIM_PYTHON` to the Python executable of a compatible external Isaac environment, then run:

```bash
bash scripts/run_sim.sh --task C04 --headless --steps 10 --out workspace/c04_smoke
bash scripts/run_sim.sh --task C04 --headless --steps 1000 --controller my_policy.py --out workspace/c04_policy
```

A controller implements `act(observation)` and returns native joint efforts. The default applies zero effort for checking the scene and scorer. See `../docs/CONTROLLER_INTERFACE.md` for observation fields, action order and output files. Use a separate output directory for each run.

The task-specific research controllers are not included. Physics, passive mechanisms and task-state readers are part of this package. The native entry uses G1; additional robot models are available through the separate robot catalog.

`assets/runtime_data/` contains two required garment initialization files. Keep this directory when copying or packaging the tasks. `portable_assets/` contains the task-specific USD dependency closures.

## Offline scoring

```bash
.venvs/core/bin/python humadojo/evaluate.py replay C04 measurements.jsonl --out result.json
```

`evaluation/` contains the physical-fact process scorer. The top-level `../evaluation/` directory contains the scoped-evidence evaluator used in the evaluator comparison; it takes a different trace schema. Both provide their input contracts.
