#!/usr/bin/env python3
"""Build/import content-addressed native cloth AssetBundles."""
import argparse,json,sys
from pathlib import Path
ROOT=Path(__file__).resolve().parents[1];sys.path.insert(0,str(ROOT/'src'))
from autobench.providers.cloth import build
p=argparse.ArgumentParser();p.add_argument('--spec',type=Path,required=True);p.add_argument('--cache',type=Path,default=ROOT/'workspace/cloth_assets');p.add_argument('--garment-python',type=Path,default=ROOT/'.venvs/cloth/bin/python');p.add_argument('--garment-root',type=Path,default=ROOT/'third_party/garmentcode');a=p.parse_args()
print(build(json.loads(a.spec.read_text()),a.cache,garment_python=a.garment_python,garment_root=a.garment_root))
