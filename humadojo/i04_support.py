"""I04 door: no locking catch; original passive hinge resistance, no action target."""
import json,math,torch
class Door:
 def __init__(self,env,assets):
  self.ob=env.scene['courtyard_door'];self.laws=json.loads((assets/'i04_door_report.json').read_text())['joint_effort_mapping'];self.ids={n:next(i for i,k in enumerate(self.ob.joint_names)if n in k)for n in self.laws};self.locked=None;self.events=[];self.steps=0
 def step(self):
  ob=self.ob;q=ob.data.joint_pos;dq=ob.data.joint_vel;door=float(q[0,self.ids['door_hinge']]);latch=float(q[0,self.ids['latch_lift']]);state=self.locked
  state=False  # User removed the lock: no latch action and no re-locking.
  if state!=self.locked:
   bounds=[0.,.003]if state else[0.,1.919862];ob.write_joint_position_limit_to_sim(torch.tensor([[bounds]],device=ob.device),joint_ids=[self.ids['door_hinge']]);self.events.append({'step':self.steps,'locked':state,'door_rad':door,'latch_rad':latch});self.locked=state
  tau=torch.zeros_like(q)
  for n,law in self.laws.items():
   i=self.ids[n];tau[:,i]=-law['coulomb_Nm']*torch.tanh(dq[:,i]/law['velocity_regularization_rad_s'])-law['viscous_Nms_rad']*dq[:,i]
  ob.set_joint_effort_target(tau);ob.write_data_to_sim();self.steps+=1
 def receipt(self):return {'native_laws':self.laws,'catch_events':self.events,'steps':self.steps,'operation_state_writes':0,'lock_enabled':False,'scope':'Push-only door; original passive resistance; no auto-open or hold-open target'}
