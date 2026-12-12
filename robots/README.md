# Robot model collection

24 robot models across six morphologies are available for task authoring and visualization. Original MJCF files retain joints, inertias and actuators. USD files contain the source home pose and original materials for static scene composition. All models use metres and retain native dimensions.

```sh
bash setup.sh --robots-all
source .venvs/core/bin/activate
python scripts/robot_catalog.py
python scripts/robot_catalog.py --check-all --out robot_checks.json
```

```python
from autobench.robot_catalog import RobotCatalog
robots = RobotCatalog()
model, data = robots.load("unitree_g1")
state = robots.step(model, data, data.ctrl.copy())
print(robots.path("unitree_g1", "usd"))
```

Native actuator inputs follow each model's MJCF definition. This interface loads, resets and steps the native models. HumaDojo policies and whole-body control adapters remain separate. The group photograph displays static model poses; it does not report task performance for these robots.

Sources and versions are recorded in `sources/provenance.json`; each source folder retains its original license and model documentation. Additional models will be included in later releases.

## Collection scene

`showroom.usda` places the 24 models in a shared scene with 167 selected assets. All scene references are relative to this checkout. The source scene preserves robot dimensions and joints. Some display props are enlarged for visibility; placement scales are recorded in `showroom_assets.json`.

Render it with the simulation environment:

```bash
"$HUMAFORGE_SIM_PYTHON" scripts/render_showroom.py --scene "$PWD/robots/showroom.usda" --out workspace/showroom --headless --width 4500 --height 2000 --samples 256
```

The rendered collection is a static model showcase. The 30 task evaluations use G1; the additional robot models have native load/reset/step checks, not task-solving policies. Ready-to-use images and the presentation PDF are in `docs/media`.
