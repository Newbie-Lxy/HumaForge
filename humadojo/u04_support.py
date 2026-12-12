"""Two native free garments and existing SI rigid-joint assemblies."""
from pathlib import Path
import json,numpy as np
from collections import deque

class AssemblyRuntime:
 def __init__(self,env,s,assets,metadata_file="u04_assemblies.json"):
  from native_assembly_math import JointMeter
  self.groups=[];meta=json.loads((assets/metadata_file).read_text())
  for a in s.get('assemblies',[]):
   if a['asset'] not in meta:continue
   data=meta[a['asset']];keys=list(data['bodies']);ids={k:i for i,k in enumerate(keys)}
   joints={n:{**j,'i0':ids[j['body0']],'i1':ids[j['body1']]}for n,j in data['joints'].items()};coms=np.array([data['bodies'][k]['COM']for k in keys])
   objects=[env.scene[a['name']+'_'+k.replace('/','_').strip('_')]for k in keys]
   self.groups.append(dict(name=a['name'],objects=objects,joints=joints,coms=coms,meter=JointMeter(joints,coms),peak=0.,last={},pivot=0.))
 def step(self):
  import torch
  from native_assembly_math import passive
  for g in self.groups:
   states=[]
   for ob in g['objects']:
    t=ob.root_physx_view.get_transforms()[0].cpu().numpy();v=ob.root_physx_view.get_velocities()[0].cpu().numpy();states.append(np.r_[t[:3],t[6],t[3:6],v])
   states=np.array(states);m=g['meter'].measure(states);f,t,r=passive(g['joints'],m,states,g['coms']);g['last']=r;g['peak']=max(g['peak'],max(abs(v['effort_SI'])for v in r.values()));g['pivot']=max(g['pivot'],max(v['pivot_error_m']for v in m.values()))
   for i,ob in enumerate(g['objects']):
    ob.instantaneous_wrench_composer.set_forces_and_torques(forces=torch.tensor(f[i].reshape(1,1,3),device=ob.device,dtype=torch.float32),torques=torch.tensor(t[i].reshape(1,1,3),device=ob.device,dtype=torch.float32),is_global=True);ob.write_data_to_sim()
 def receipt(self):return [dict(name=g['name'],native_laws={k:v['native_SI_law']for k,v in g['joints'].items()},max_joint_pivot_error_m=g['pivot'],peak_abs_effort_SI=g['peak'],final=g['last'],operation_state_writes=0)for g in self.groups]

class Garments:
 def __init__(self):self.adapters={};self.history={};self.latest={};self.windows={};self.weights={};self.seeds={}
 def spawn_factory(self,item):
  def spawn(path,cfg,translation=None,orientation=None):
   import isaaclab.sim as sim
   from autobench.runtime.surface import SurfaceAdapter
   simulation=sim.SimulationContext.instance();adapter=SurfaceAdapter(simulation,asset=Path(item['asset']),path='/World/U04_'+item['name'],position=item['pos'],rotation=item['rotation'],solver=dict(iterations=128,collision_pair_updates=16,collision_multiplier=8))
   self.adapters[item['name']]=adapter;self.history[item['name']]=[];self.windows[item['name']]=deque(maxlen=51)
   weights=np.zeros(len(adapter.initial))
   for column in range(3):np.add.at(weights,adapter.faces[:,column],adapter.areas/3)
   self.weights[item['name']]=weights/weights.sum()
   if item.get('seed_path'):self.seeds[item['name']]=item
   prim=simulation.stage.GetPrimAtPath(adapter.path);sim.standardize_xform_ops(prim);return prim
  return spawn
 def initialize(self):
  import hashlib
  for n,a in self.adapters.items():
   a.initialize()
   if n in self.seeds:
    item=self.seeds[n];path=Path(item['seed_path']);assert hashlib.sha256(path.read_bytes()).hexdigest()==item['seed_sha256'];data=np.load(path);a.set_state(data['positions'],data['velocities'])
 def sample(self):
  for n,a in self.adapters.items():
   s=a.read();v=np.linalg.norm(s['velocities'],axis=1);self.latest[n]=s;self.history[n].append([float(v.max()),float(np.quantile(v,.99)),float(np.sqrt(np.sum(self.weights[n]*v*v)))]);self.windows[n].append(s['positions'].copy())
 def save(self,out):
  checks={}
  for n,a in self.adapters.items():
   s=a.read();h=np.array(self.history[n]);p=s['positions'];window=np.array(self.windows[n]);span=np.linalg.norm(np.ptp(window,axis=0),axis=1);checks[n]=dict(nodes=len(p),position_window_samples=len(window),last_s_max_vertex_span_m=float(span.max()),last_s_p99_vertex_span_m=float(np.quantile(span,.99)),last_s_area_fraction_span_below2mm=float(self.weights[n][span<.002].sum()),last_s_mass_weighted_rms_speed=float(h[-50:,2].max()),triangles=len(s['faces']),finite=bool(np.isfinite(p).all()),last_s_max_node_speed=float(h[-50:,0].max()),last_s_p99_speed=float(h[-50:,1].max()),min_z_m=float(p[:,2].min()),max_z_m=float(p[:,2].max()),attachments=s['attachments'],solver=a.solver,material=a.material,visual_deformation=s['visual_deformation'],operation_node_state_writes=0,initial_node_state_writes=1 if n in self.seeds else 0,seed=self.seeds.get(n))
   np.savez_compressed(out/('garment_'+n+'.npz'),positions=p,velocities=s['velocities'],faces=s['faces'],rest_areas=s['rest_areas'],initial=a.initial,rest=a.rest,speed_history=h,final_s_position_samples=window[::10])
  return checks
