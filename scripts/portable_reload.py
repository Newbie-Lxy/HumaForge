#!/usr/bin/env python3
"""Validate relocated bundle; simulation executes only with --run."""
import argparse,json,subprocess,sys
from pathlib import Path
try:
    from portable import reload_plan,validate_bundle,execute_replay
except ImportError:
    sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'src'))
    from autobench.portable import reload_plan,validate_bundle,execute_replay
p=argparse.ArgumentParser()
p.add_argument('--bundle',required=True);p.add_argument('--robolab',required=True)
p.add_argument('--out',required=True);p.add_argument('--run',action='store_true')
a=p.parse_args()
if a.run:
    report=execute_replay(a.bundle,a.robolab,a.out)
    print(json.dumps(report,indent=2),flush=True)
    raise SystemExit(report['exit_code'])
validation=validate_bundle(a.bundle);plan=reload_plan(a.bundle,a.robolab,a.out)
print(json.dumps({'validation':validation,'run_plan':plan,'executed':False},indent=2),flush=True)
