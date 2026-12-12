"""Rational 960 Hz physics / nominal 50 Hz control scheduler.
Commands are sampled on the first physics boundary at or after each control
interval. Quantization is bounded by one physics tick; every five control
intervals is exactly 96 ticks. Rendering/pause does not advance this clock.
"""
class Clock:
 def __init__(self):self.reset()
 def reset(self):self.control_intervals=0;self.physics_ticks=0;self.rows=[]
 def next_steps(self):
  self.control_intervals+=1
  target=(self.control_intervals*96+4)//5
  count=target-self.physics_ticks;self.physics_ticks=target
  self.rows.append([self.control_intervals,target,count,target/960,self.control_intervals/50])
  return count
 def receipt(self):
  return dict(physics_hz=960,nominal_control_hz=50,control_intervals=self.control_intervals,physics_ticks=self.physics_ticks,actual_elapsed_s=self.physics_ticks/960,nominal_elapsed_s=self.control_intervals/50,max_quantization_s=max((r[3]-r[4]for r in self.rows),default=0),phase_sequence='20,19,19,19,19',policy='one command per nominal20ms interval; held until next causal physics boundary; no interpolated state writes')

def environment_class(base):
 class MultiRateEnv(base):
  def __init__(self,*a,**kw):self.multirate_clock=Clock();super().__init__(*a,**kw)
  @property
  def step_dt(self):return .02 # Explicit nominal controller/reward/event period.
  @property
  def actual_elapsed_s(self):return self.multirate_clock.physics_ticks/960
  def step(self,action):
   count=self.multirate_clock.next_steps();self.cfg.decimation=count
   before=self._sim_step_counter;result=super().step(action)
   assert self._sim_step_counter-before==count,'Physics clock did not execute scheduled substeps'
   return result
  def reset_eval_state(self):super().reset_eval_state();self.multirate_clock.reset()
 return MultiRateEnv

if __name__=='__main__':
 import json
 c=Clock();assert [c.next_steps()for _ in range(5)]==[20,19,19,19,19]
 for _ in range(49995):c.next_steps()
 assert c.physics_ticks==960000 and c.receipt()['max_quantization_s']<=1/960+1e-12
 before=c.receipt();assert c.receipt()==before # no render/read advancement
 c.reset();assert c.physics_ticks==0 and c.next_steps()==20
 print(json.dumps(dict(exact_1000_second_clock=True,causal_tick_bound=True,reset_phase=True,pause_read_invariance=True,scope='rational clock math; physical integration and reset need separate evidence')))
