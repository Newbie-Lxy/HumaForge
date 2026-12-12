"""Acquire existing run.sh lock/GPU management, then launch isolated CPU Warp child."""
import argparse,subprocess,sys
from pathlib import Path
p=argparse.ArgumentParser();p.add_argument('--asset',required=True);p.add_argument('--out',required=True);p.add_argument('--frames',default='600');a,_=p.parse_known_args()
cmd=[str(Path(__file__).resolve().parents[1]/'.venvs/cloth/bin/python'),str(Path(__file__).with_name('garmentcode_offline.py')),'--asset',a.asset,'--out',a.out,'--frames',a.frames]
raise SystemExit(subprocess.run(cmd).returncode)
