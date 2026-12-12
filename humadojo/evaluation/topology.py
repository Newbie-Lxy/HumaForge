"""Watch authored physics topology without changing it or re-traversing each tick.
PhysX tensor writes are separately observed by StateWriteGuard. This is an
integrity check, not a security boundary against an adversarial Python process.
"""
import hashlib,json

class TopologyWatch:
 def __init__(self,stage,roots):
  from pxr import Tf,Usd
  self.stage=stage;self.roots=tuple(roots);self.changed=False;self.baseline=self.snapshot()
  self.registration=Tf.Notice.Register(Usd.Notice.ObjectsChanged,self.notice,stage)
 def relevant(self,path):
  s=str(path);return any(s==r or s.startswith(r+'/')or s.startswith(r+'.')for r in self.roots)
 def notice(self,notice,sender):
  if any(self.relevant(p)for p in notice.GetResyncedPaths()):self.changed=True
  if any(self.relevant(p)and ('.physics:'in str(p)or '.physx'in str(p)or '.drive:'in str(p)or str(p).endswith('.apiSchemas'))for p in notice.GetChangedInfoOnlyPaths()):self.changed=True
 def snapshot(self):
  from pxr import UsdPhysics
  result=[]
  for p in self.stage.Traverse():
   if not self.relevant(p.GetPath()):continue
   relevant=p.HasAPI(UsdPhysics.RigidBodyAPI)or p.HasAPI(UsdPhysics.CollisionAPI)or p.IsA(UsdPhysics.Joint)
   if not relevant:continue
   attrs={a.GetName():str(a.Get())for a in p.GetAttributes()if a.GetName().startswith(('physics:','physxRigidBody:','physxCollision:','physxJoint:','physxArticulation:','drive:'))}
   rels={r.GetName():[str(x)for x in r.GetTargets()]for r in p.GetRelationships()if r.GetName().startswith('physics:')}
   result.append([str(p.GetPath()),p.GetTypeName(),list(p.GetAppliedSchemas()),attrs,rels])
  return hashlib.sha256(json.dumps(result,sort_keys=True).encode()).hexdigest()
 def intact(self):
  if not self.changed:return True
  return self.snapshot()==self.baseline
 def close(self):self.registration.Revoke()
