#!/usr/bin/env python3
"""List models, or load/reset/step each native model without a GPU."""
import argparse,json,sys
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/"src"))
from autobench.robot_catalog import RobotCatalog
p=argparse.ArgumentParser();p.add_argument("--check-all",action="store_true");p.add_argument("--robot");p.add_argument("--out",type=Path);a=p.parse_args()
c=RobotCatalog();rows=[]
if a.check_all or a.robot:
    import numpy as np
    for entry in c.list():
        if a.robot and entry["id"] != a.robot:continue
        m,d=c.load(entry["id"])
        result=c.step(m,d,d.ctrl.copy(),steps=10)
        assert np.all(np.isfinite(result["qpos"])) and np.all(np.isfinite(result["qvel"]))
        assert not any(w.number for w in d.warning), (entry["id"], "MuJoCo warning during step")
        c.reset(m,d)
        rows.append({"id":entry["id"],"joints":m.njnt,"nq":m.nq,"actuators":m.nu,"load_reset_step":"pass","steps":10})
    if not rows:raise ValueError("Unknown robot")
else:rows=c.list()
text=json.dumps(rows,indent=2)
if a.out:a.out.write_text(text)
print(text)
