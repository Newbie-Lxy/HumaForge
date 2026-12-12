"""Use the existing audited free G1; never modify the read-only source robot.
The old USD left a fixed joint to a non-rigid empty IMU transform, which PhysX
can interpret as an anchor to the world. The previously audited M03 derivative
removes only that joint and preserves all positive-mass links and geometry.
"""
from pathlib import Path
import json,hashlib
ROOT=Path(__file__).resolve().parent/'robot'
def resource():
 report=json.loads((ROOT/'conversion.json').read_text())
 path=ROOT/'g1.usda'
 if hashlib.sha256(path.read_bytes()).hexdigest()!=report['usd_sha256']:raise RuntimeError('Robot asset changed')
 return {'usd_path':str(path),'xml_path':str(ROOT/'g1.xml'),'report':report}

def check_free_robot(stage,root='/World/envs/env_0/robot'):
 from pxr import UsdPhysics
 failures=[]
 for p in stage.Traverse():
  if not str(p.GetPath()).startswith(root+'/')or not p.IsA(UsdPhysics.Joint)or p.GetAttribute('physics:jointEnabled').Get()is False:continue
  for side in ['body0','body1']:
   targets=p.GetRelationship('physics:'+side).GetTargets()
   if len(targets)!=1 or not stage.GetPrimAtPath(targets[0]).HasAPI(UsdPhysics.RigidBodyAPI):failures.append(str(p.GetPath())+':'+side)
 if failures:raise RuntimeError('Robot has world/non-rigid joint endpoint(s): '+str(failures))
 return dict(no_world_or_nonrigid_joint_endpoints=True)
