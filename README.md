<p align="center">
  <a href="#quick-start">🚀&nbsp;Quick&nbsp;start</a> &emsp;
  <a href="humadojo/README.md">🤖&nbsp;HumaDojo</a> &emsp;
  <a href="assets/README.md">📦&nbsp;Assets</a> &emsp;
  <a href="#evaluation">📊&nbsp;Evaluation</a> &emsp;
  <a href="#citation">📖&nbsp;Citation</a>
</p>

[![HumaForge — Whole-body humanoid robotics tasks, interactive assets and evaluation results](docs/media/fig1.png)](docs/media/fig1.png)

## HumaForge

**HumaForge** builds whole-body humanoid benchmarks from natural-language requests. It brings together interactive objects, scenes, robot actions and scoring rules. You can edit an object or a task and recheck the parts that depend on it.

**HumaDojo** puts the Unitree G1 to the test across 30 tasks in seven capability groups. The evaluator tracks physical interactions over time, including which body part made contact, the order of actions and how long the robot held a position. The repository also includes a library of [454 interactive assets](assets/README.md) and a catalog of [24 robot models](robots/README.md).

## Quick start

Clone the repository and list the available tasks with Python 3.11–3.13. You can inspect scoring rules before downloading any assets.

```bash
git clone https://github.com/Newbie-Lxy/HumaForge.git
cd HumaForge
python3 humadojo/evaluate.py list
```

On Linux x86-64 with `venv` installed, run the setup script to create `.venvs/core` and fetch the G1 model, task scenes and asset library from [GitHub Releases](https://github.com/Newbie-Lxy/HumaForge/releases/tag/v0.1.0).

```bash
bash setup.sh
python3 scripts/fetch_resources.py --verify
```

<details>
<summary>Download options and local archives</summary>

```bash
bash setup.sh --download-only  # Download the default resources
bash setup.sh --robots-all     # Include all 24 robot models
```

Both download options skip Python installation. To reuse local archives, run `HUMAFORGE_RESOURCE_SOURCE=/path/to/release-assets bash setup.sh`. Setup still needs access to Python packages.

</details>

## Evaluation

### Inspect the scoring rules

Choose a task ID from the list. The [scorer](humadojo/evaluation/README.md) prints the required measurements, point values and termination conditions.

```bash
read -rp "Task ID: " TASK_ID
python3 humadojo/evaluate.py contract "$TASK_ID"
```

### Run a policy in simulation

Use a separate Python environment with Isaac Lab and RoboLab installed. Set the path to its Python executable and check that the scene loads with ten zero-effort steps.

```bash
export HUMAFORGE_SIM_PYTHON=/path/to/simulator/bin/python
bash scripts/run_sim.sh --task "$TASK_ID" --headless --steps 10 --out workspace/check
```

Implement [`act(observation)`](docs/CONTROLLER_INTERFACE.md) in `my_policy.py` to return one effort per joint. To repeat a run, use the same policy, task ID and scene seed. The three reference seeds are `1001`, `1002` and `1003`.

```bash
bash scripts/run_sim.sh --task "$TASK_ID" --scene-seed 1001 --controller my_policy.py \
  --headless --steps 1000 --out workspace/run
```

Read the score in `workspace/run/run_result.json`. Use a fresh output directory for each run.

### Reproduce the score offline

Replay the recorded measurements with the same task ID and code version. This step only requires Python.

```bash
python3 humadojo/evaluate.py replay "$TASK_ID" \
  workspace/run/scoring/physical_facts.jsonl.gz --out result.json
```

Compare `last` in `result.json` with `score` in `run_result.json`. The [scoped-evidence evaluator](evaluation/README.md) used in the paper’s evaluator comparison takes a separate trace format.

<details>
<summary>Create a task request</summary>

```bash
.venvs/core/bin/humaforge --workspace ./workspace request demo "Build a robot task for placing an object in a container."
.venvs/core/bin/humaforge --workspace ./workspace next
```

These commands queue a request and show the next step. Generating a new task requires a configured model worker and external generation backends.

</details>

<details>
<summary>Run the framework and scoring tests</summary>

```bash
.venvs/core/bin/python -m pytest -q tests
PYTHONPATH=humadojo:humadojo/evaluation:src .venvs/core/bin/python -m pytest -q humadojo/evaluation
```

</details>

## License

HumaForge is licensed under [MITNC-1.0](LICENSE). Third-party [assets](third_party/ASSET_SOURCE_NOTICES.md), [software](third_party/sources.lock.yaml) and robot models retain their respective licenses.

## Citation

```bibtex
@misc{humaforge2026,
  author = {{HumaForge contributors}},
  title  = {{HumaForge}: A Scalable Task Generator and Benchmark with
            Interactive Asset Synthesis for Whole-Body Humanoid Robotics},
  year   = {2026},
  url    = {https://github.com/Newbie-Lxy/HumaForge}
}
```
