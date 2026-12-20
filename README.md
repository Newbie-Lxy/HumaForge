[![HumaForge — Whole-body humanoid robotics tasks, interactive assets and evaluation results](docs/media/fig1.png)](docs/media/fig1.png)

<p align="center">
  <a href="humadojo/README.md">HumaDojo</a> &nbsp; · &nbsp;
  <a href="assets/README.md">Asset library</a> &nbsp; · &nbsp;
  <a href="robots/README.md">Robot models</a>
</p>

## Quick start

On Linux x86-64 with Python 3.11–3.13 and `venv`, install HumaForge and list the 30 HumaDojo tasks.

```bash
git clone https://github.com/Newbie-Lxy/HumaForge.git
cd HumaForge
bash setup.sh
python3 humadojo/evaluate.py list
```

Setup creates `.venvs/core` and downloads the Unitree G1 model, task scenes and 454 assets from [GitHub Releases](https://github.com/Newbie-Lxy/HumaForge/releases/tag/v0.1.0). To browse tasks and scoring rules with Python alone, skip `bash setup.sh`.

<details>
<summary>Download options and local archives</summary>

```bash
bash setup.sh --download-only  # Download the default resources
bash setup.sh --robots-all     # Include all 24 robot models
python3 scripts/fetch_resources.py --verify
```

Both download options skip Python installation. To reuse local archives, run `HUMAFORGE_RESOURCE_SOURCE=/path/to/release-assets bash setup.sh`. Setup still needs access to Python packages.

</details>

## Evaluate a policy

Choose a task ID from the list to inspect its [scoring rules](humadojo/evaluation/README.md).

```bash
read -rp "Task ID: " TASK_ID
python3 humadojo/evaluate.py contract "$TASK_ID"
```

Simulation requires a separate Python environment with Isaac Lab and RoboLab. Implement [`act(observation)`](docs/CONTROLLER_INTERFACE.md) in `my_policy.py` and set the simulator Python path.

```bash
export HUMAFORGE_SIM_PYTHON=/path/to/simulator/bin/python
bash scripts/run_sim.sh --task "$TASK_ID" --controller my_policy.py \
  --headless --steps 1000 --out workspace/run
```

Read the score in `workspace/run/run_result.json`. Use a fresh output directory for each run.

<details>
<summary>Rescore a recorded run offline</summary>

Use the same task ID and code version that produced the log.

```bash
python3 humadojo/evaluate.py replay "$TASK_ID" \
  workspace/run/scoring/physical_facts.jsonl.gz --out result.json
```

For runs recorded with [v0.1.0](https://github.com/Newbie-Lxy/HumaForge/tree/v0.1.0), use the scorer from that tag. The [scoped-evidence evaluator](evaluation/README.md) uses a separate trace format.

</details>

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

[MIT](LICENSE) covers HumaForge code, documentation, tasks and original assets. The [v0.1.0 CC0 dedication](https://github.com/Newbie-Lxy/HumaForge/blob/v0.1.0/LICENSE) still applies to that release’s original material. Third-party content retains its own terms. See the [asset notices](third_party/ASSET_SOURCE_NOTICES.md), [upstream sources](third_party/sources.lock.yaml) and individual model licenses.
