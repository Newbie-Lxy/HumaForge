# HumaDojo process scoring

`engine.py` and `rules.py` implement the process scores of the 30 tasks. `runtime.py` connects simulator readers and passive mechanisms. Use `humadojo/run.py` through `scripts/run_sim.sh` in the integrated distribution, or inspect/replay measured facts with `humadojo/evaluate.py`.

The `test_*.py` files check scoring semantics, task-specific measurement geometry and input contracts. The top-level `tests/test_u04_measurements.py` additionally checks cloth carry history and collider geometry.

```bash
PYTHONPATH=humadojo:humadojo/evaluation:src .venvs/core/bin/python -m pytest humadojo/evaluation -q
```
