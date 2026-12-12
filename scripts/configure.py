"""Resolve bundled backend paths for this checkout; no credentials are copied."""
from pathlib import Path
import json
r=Path(__file__).resolve().parents[1]
p=r/'configs/local_paths.yaml'
paths={'asset_library':r/'assets','artisan':r/'third_party/artisan_wrapper','robolab':r/'third_party/robolab','bigym2':r/'third_party/bigym2','scenesmith':r/'third_party/scenesmith','scenesmith_python':r/'third_party/scenesmith/.venv/bin/python','usd_python':r/'.venvs/core/bin/python','cloth_python':r/'.venvs/cloth/bin/python'}
p.write_text('\n'.join(k+': '+json.dumps(str(v)) for k,v in paths.items())+'\n')
print(p)
