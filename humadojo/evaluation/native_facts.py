"""Read-only helpers for the remaining task-specific evidence bindings."""
import json,math
import numpy as np
from pathlib import Path
from world import World
from measurements import rotation,inside,BindingError
from support import ImpulseSupport
from transport_facts import UnsupportedTravel

class NativeFacts:
 def __init__(self,env,scene,assets,context=None):
  self.w=World(env,scene);self.env=env;self.scene=scene;self.assets=Path(assets);self.context=context or {};self.windows={};self.transfers={};self.meters={}
 def close(self):self.w.close()
 def read(self,t,rows):
  self.w.update(t,rows);f=self.w.common();f.update(getattr(self,'read_'+self.scene['task_id'])());return f
 def state(self,n,body=None):
  if body is None:return self.w.state(n)
  ob=self.env.scene[n];return ob.data.body_state_w[0,ob.body_names.index(body)].cpu().numpy()
 def points(self,n,body=None):
  p=self.w.points(n)
  return p if body is None else p[self.w.clouds[n].ids==self.env.scene[n].body_names.index(body)]
 def local(self,points,n,body=None):
  s=self.state(n,body);return (np.asarray(points)-s[:3])@rotation(s[3:7])
 def selector(self,n,body=None):return self.w.selector(n)+(body+'/'if body else '')
 def q(self,n,joint,velocity=False):
  a=self.env.scene[n];return float((a.data.joint_vel if velocity else a.data.joint_pos)[0,a.joint_names.index(joint)])
 def force(self,n,other,body=None,vertical=False):return self.w.contact(self.selector(n,body),other,vertical)
 def avg(self,key,value,gap=0.):
  w=self.w;return self.windows.setdefault(key,ImpulseSupport()).update(w.t,w.dt,value,gap)
 def hand(self,n,body=None):return self.force(n,('left_dex1_finger','right_dex1_finger'),body)>.1
 def moved(self,n,distance=.03):return np.linalg.norm(self.w.state(n)[:3]-self.w.initial[n][:3])>distance
 def transport(self,n,held,supported):
  tracker=self.transfers.setdefault(n,UnsupportedTravel());bad=tracker.update(self.w.state(n)[:3],held,supported)
  return tracker.started and not bad,bad
 def container(self,obj,host,lo,hi,body=None,tolerance=.002):return inside(self.local(self.points(obj),host,body),lo,hi,tolerance)
 def fixed_pose(self,n):
  o=next(o for o in self.scene['objects']if o['name']==n)
  return np.array(o['pos']),rotation(o['rot'])if 'rot'in o else rotation([math.cos(o['yaw']/2),0,0,math.sin(o['yaw']/2)])
 def in_fixed(self,n,host,lo,hi,tolerance=.002):
  p,R=self.fixed_pose(host);return inside((self.points(n)-p)@R,lo,hi,tolerance)
 def assembly(self,filename,group):
  from native_assembly_math import JointMeter
  key=(filename,group)
  if key not in self.meters:
   m=json.loads((self.assets/filename).read_text())[group];keys=list(m['bodies']);ids={n:i for i,n in enumerate(keys)}
   js={n:{**j,'i0':ids[j['body0']],'i1':ids[j['body1']]}for n,j in m['joints'].items()}
   self.meters[key]=(keys,JointMeter(js,np.array([m['bodies'][k]['COM']for k in keys])))
  keys,meter=self.meters[key];states=np.array([self.state(group+'_'+k.strip('/').replace('/','_'))for k in keys]);return meter.measure(states)
 def observed(self,key):
  recorder=self.context.get('observations')
  if recorder is None:raise BindingError(self.scene['task_id']+': actual robot RGB/depth evidence recorder required')
  return recorder.evidence.get(key,False)
 def mechanism(self,key):
  runtime=self.context.get('passive')
  if runtime is None or getattr(runtime,key,None)is None:raise BindingError('Missing actual running mechanism: '+key)
  return getattr(runtime,key)
