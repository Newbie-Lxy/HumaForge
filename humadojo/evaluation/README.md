# HumaDojo process scoring

`engine.py` and `rules.py` implement the process scores of the 30 tasks. `runtime.py` connects simulator readers and passive mechanisms. Use `humadojo/run.py` through `scripts/run_sim.sh` in the integrated distribution, or inspect/replay measured facts with `humadojo/evaluate.py`.

## Scoring protocol

Run `python3 humadojo/evaluate.py contract TASK_ID` from the repository root to see the exact inputs, weights and termination conditions. Use the version that recorded the measurements when replaying earlier runs. The [v0.1.0 snapshot](https://github.com/Newbie-Lxy/HumaForge/tree/v0.1.0) includes its original scorer.

| Task | What earns credit |
| --- | --- |
| C01 | Position the chair (15), stand on it (25), remove the box by hand (30) and deliver it on the ground (30). The box may drop after hand contact on the chair. |
| C02 | For each of two items, pick it up (15), then deposit it through the foot-operated lid and release it in the bin for two seconds (35). |
| H01 | Stow the book (20), close the loaded drawer (15), move the ball (25) and reach the meeting area with it (40). Either order is valid. The robot may push, kick or carry the ball. |
| H03 | At each ledge, position the shared chair (10), establish foot support (10) and clear the paper by hand (25). Finish standing on the ground for two seconds (10). |
| I03 | Expose the labels (25), place tables in any marked positions (35) and match the numbers (40). Success requires all four feet of each table supported and the robot's hands released. |
| P02 | Each of three original dominoes earns 100/3 points while upright, released and stable in the original tray for two seconds after crouched hand manipulation. |

For C02, H03 and P02, the two-second holds are part of the component expressions. The additional terminal hold is zero. Success gives a base score of 100. Incomplete episodes receive up to 99 points. M03, S02, S03 and H05 can incur a single 10-point deduction for incidental contact.

Room or corridor bounds alone do not terminate M02, M03, S02 or U03. Required route steps still apply. U03 checks wheel traversal and rejects bypasses and a fixed cart base.

## Tests

The `test_*.py` files check scoring semantics, task-specific measurement geometry and input contracts. The top-level `tests/test_u04_measurements.py` additionally checks cloth carry history and collider geometry.

```bash
PYTHONPATH=humadojo:humadojo/evaluation:src .venvs/core/bin/python -m pytest humadojo/evaluation -q
```
