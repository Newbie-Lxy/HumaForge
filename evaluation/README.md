# Scoped-evidence evaluator

The configurations and task cards here are frozen inputs for the evaluator comparison. For the current HumaDojo tasks, use [the process scorer](../humadojo/evaluation/README.md) with the matching [task definitions](../humadojo/tasks).

`scorer.py` exposes `evaluate(config, trace)`. `configs/` holds the task-specific configurations and `task_cards/` holds their instructions. Use `contract.schema.json` and `trace.schema.json` to validate inputs.

```python
import importlib.util, json
from pathlib import Path
root = Path("evaluation")
spec = importlib.util.spec_from_file_location("humaforge_acceptance", root / "scorer.py")
module = importlib.util.module_from_spec(spec)
spec.loader.exec_module(module)
config = json.loads((root / "configs/C04.json").read_text())
trace = json.loads(Path("my_scoped_trace.json").read_text())
print(module.evaluate(config, trace))
```

The return value includes the decision, component judgments, violated requirements and missing inputs. This evaluator consumes scoped physical evidence; it does not execute an LLM to judge a video. Its input format is distinct from the HumaDojo process scorer's per-step physical-fact format. The native benchmark runtime connects the latter automatically through `humadojo/run.py`.
