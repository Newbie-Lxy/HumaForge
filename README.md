# HumaForge

HumaForge builds robot benchmark tasks from natural-language requirements. HumaDojo contains 30 humanoid tasks. This first release includes the construction framework, editable task specifications, scene specifications, evaluation code, and a mixed collection of generated and collected assets. More assets and the integrated backend distribution are planned for later releases.

The v0.1.0 release includes 131 generated and 323 collected USD assets and a catalog of 24 robot models. It supports offline score replay and task authoring. Live generation and simulation require compatible external backends and a model worker or a controller, respectively.

## Install the framework and download resources

Use Linux x86-64 with Python 3.11–3.13 and venv. Setup creates an isolated environment including CPU PyTorch for evaluation.

```bash
git clone https://github.com/Newbie-Lxy/HumaForge.git
cd HumaForge
bash setup.sh
```

This installs the framework and downloads HumaDojo's scene resources, G1 and the full asset library. Resource files are GitHub Release attachments; they are not stored in Git history. The installer verifies file hashes, supports retries and partial HTTP downloads, and skips unchanged resources.

```bash
bash setup.sh --download-only  # resources only, without Python installation
bash setup.sh --robots-all     # also download the additional robot collection
python3 scripts/fetch_resources.py --verify
```

To install from previously downloaded Release attachments, set `HUMAFORGE_RESOURCE_SOURCE=/path/to/release-assets` when running the same commands. Cached archives are under `.resource-cache` and can be deleted after installation.


After installation:

```bash
.venvs/core/bin/humaforge --help
.venvs/core/bin/humaforge --workspace ./workspace request demo "Build a robot task for placing an object in a container."
.venvs/core/bin/humaforge --workspace ./workspace next
```

The request command creates a generation work item. Completing generation requires a configured model worker and generation backends.

## Inspect or replay task scoring without a simulator

```bash
.venvs/core/bin/python humadojo/evaluation/cli.py --help
.venvs/core/bin/python humadojo/evaluate.py list
.venvs/core/bin/python humadojo/evaluate.py contract C04
.venvs/core/bin/python humadojo/evaluate.py replay C04 path/to/physical_measurements.jsonl --out result.json
```

The replay input must contain the measurements required by the chosen task. Camera images or action descriptions alone are not sufficient. Controller code can remain separate: collect simulator measurements during execution, and feed them to the scorer. `docs/CONTROLLER_INTERFACE.md` describes this boundary.

## Models and assets

See the [asset loader](assets/README.md), [robot catalog](robots/README.md) and [controller interface](docs/CONTROLLER_INTERFACE.md). The HumaDojo reference scenes use the official seeds 1001, 1002 and 1003. Operators supply their own policies. The interface examples show how to provide joint efforts.

## License and credit

The authors dedicate all rights they hold in the code, documentation, task definitions and resources to the public domain under [CC0 1.0](LICENSE). You may use, modify, redistribute and commercialize these contributions without permission or attribution.

Third-party components retain their own terms, including attribution, share-alike and commercial-use restrictions where applicable. See the [asset notices](third_party/ASSET_SOURCE_NOTICES.md), [upstream sources](third_party/sources.lock.yaml), bundled notices and individual model licenses. Asset manifests record provenance. HumaForge provides integration interfaces for existing tools including RoboLab, BiGym2, Artisan and SceneSmith.

## Verify the installation

Run from the repository root. The first suite checks the framework. The second checks scoring rules, physical measurements and controller interfaces using CPU fixtures.

```bash
.venvs/core/bin/python -m pytest -q tests
PYTHONPATH=humadojo:humadojo/evaluation:src .venvs/core/bin/python -m pytest -q humadojo/evaluation
```
