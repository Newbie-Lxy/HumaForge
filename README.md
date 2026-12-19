<h1 align="center">HumaForge</h1>
<p align="center"><strong>Task generation and evaluation for whole-body humanoid robotics</strong></p>

<p align="center">
  <a href="humadojo/README.md"><img alt="HumaDojo tasks" src="https://img.shields.io/badge/HumaDojo-155E75?style=for-the-badge"></a>
  <a href="https://github.com/Newbie-Lxy/HumaForge/releases/tag/v0.1.0"><img alt="Download resources" src="https://img.shields.io/badge/Resources-0F766E?style=for-the-badge"></a>
  <a href="docs/CONTROLLER_INTERFACE.md"><img alt="Controller guide" src="https://img.shields.io/badge/Controller_Guide-334155?style=for-the-badge"></a>
</p>

<p align="center">
  <a href="docs/media/README.md"><img src="docs/media/robots_24_clean.png" width="100%" alt="A simulated showroom with 24 robot models surrounded by shelves of interactive objects"></a>
</p>

**HumaForge** turns natural-language task descriptions into benchmark tasks by connecting interactive objects, scenes, robot actions and scoring rules. **HumaDojo** brings these pieces together in **30 tasks across seven capabilities**, from climbing stairs to coordinating hand and foot movements.

The [asset library](assets/README.md) contains 454 USD assets (131 generated and 323 collected). The [robot catalog](robots/README.md) includes the 24 models shown above. HumaDojo uses the Unitree G1 for evaluation.

## Explore a task

With Python 3.11–3.13, you can inspect every task's scoring rules directly after cloning. This step uses only the Python standard library.

```bash
git clone https://github.com/Newbie-Lxy/HumaForge.git
cd HumaForge
python3 humadojo/evaluate.py list
python3 humadojo/evaluate.py contract C04
```

In [C04](humadojo/tasks/C04.json), the robot sits down, presses and releases three pedals in the displayed order, then confirms by hand. The command prints the required measurements, scoring rules and conditions that end the episode.

| Stage | Points |
| --- | ---: |
| Sit on the training seat | 10 |
| Press and release each pedal in sequence | 3 × 25 |
| Confirm and remain stable for two seconds | 15 |

## Install HumaForge

On Linux x86-64 with Python 3.11–3.13 and `venv`, run this from the repository root.

```bash
bash setup.sh
```

Setup creates `.venvs/core`, installs the framework and CPU PyTorch, and downloads the G1 model, task scenes and asset library from [GitHub Releases](https://github.com/Newbie-Lxy/HumaForge/releases/tag/v0.1.0). Downloads resume after interruptions and are verified against [the manifest](resources.json).

<details>
<summary>Download options and offline resources</summary>

```bash
bash setup.sh --download-only  # Fetch the default resources
bash setup.sh --robots-all     # Include the additional robot models
python3 scripts/fetch_resources.py --verify
```

Both download options skip Python installation. To reuse local archives, run `HUMAFORGE_RESOURCE_SOURCE=/path/to/release-assets bash setup.sh`. You can remove `.resource-cache` after installation.

</details>

## Evaluate a policy

The [controller guide](docs/CONTROLLER_INTERFACE.md) explains how to connect a policy to an external Isaac simulation environment. Your policy receives images and robot state and returns joint efforts. The [HumaDojo runtime](humadojo/README.md) records physical measurements at each step. The reference scenes use seeds 1001, 1002 and 1003.

To rescore an existing run offline, pass its measurement log to the [process scorer](humadojo/evaluation/README.md).

```bash
python3 humadojo/evaluate.py replay C04 physical_measurements.jsonl --out result.json
```

Use the fields listed by `contract C04`. The separate [scoped-evidence evaluator](evaluation/README.md) accepts a different trace format for evaluator comparisons.

**H01 in v0.1.0** has a mismatch between the [instructions](humadojo/tasks/H01.json) and the [scorer](humadojo/evaluation/rules.py#L101). The instructions allow either order and permit kicking the ball. The scorer requires the book to be stowed first and the ball to be carried by hand.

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

## License and credits

The authors dedicate their rights in the code, documentation, task definitions and resources to the public domain under [CC0 1.0](LICENSE).

Third-party models, assets and software retain their own terms. See the [asset notices](third_party/ASSET_SOURCE_NOTICES.md), [upstream sources](third_party/sources.lock.yaml) and individual model licenses for attribution, share-alike and commercial-use conditions.

HumaForge includes interfaces for RoboLab, BiGym2, Artisan and SceneSmith.
