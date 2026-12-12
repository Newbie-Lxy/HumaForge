"""Impulse-derived support over one 20ms control interval.
A finite averaging window suppresses contact-solver impulse pulsing, not motion.
Support clears immediately when the physical footprint separates >2mm. No
synthetic gravity load or frozen contact force is inserted for missing reports.
"""
from collections import deque

class ImpulseSupport:
 def __init__(self,window=.02,gap_tolerance=.002):
  self.window=window;self.gap_tolerance=gap_tolerance;self.rows=deque();self.previous=None
 def reset(self):self.rows.clear();self.previous=None
 def update(self,t,dt,normal_force,minimum_gap):
  if self.previous is not None and (t<=self.previous or t-self.previous>dt*1.01):self.rows.clear()
  self.previous=t
  if abs(minimum_gap)>self.gap_tolerance:
   self.rows.clear();return 0.
  self.rows.append((t,dt,max(0.,normal_force)*dt))
  while self.rows and self.rows[0][0]<=t-self.window+1e-10:self.rows.popleft()
  duration=sum(d for _,d,_ in self.rows)
  return sum(impulse for _,_,impulse in self.rows)/max(duration,dt)

class ContactPatchSupport:
 """Average a measured pair impulse only while its actual patch stays touching.
 Both patch anchors follow their real body poses. This avoids treating the
 corner of a rotated sphere's bounding box as the sphere's contact surface.
 """
 def __init__(self):
  self.window=ImpulseSupport();self.anchors=None
 def update(self,t,dt,force,positions,a_pos,a_R,b_pos,b_R):
  import numpy as np
  if positions and force>.05:
   p=np.asarray(positions[0]);self.anchors=((p-a_pos)@a_R,(p-b_pos)@b_R)
  gap=1.
  if self.anchors is not None:
   a=self.anchors[0]@a_R.T+a_pos;b=self.anchors[1]@b_R.T+b_pos
   gap=float(np.linalg.norm(a-b))
  return self.window.update(t,dt,force,gap)
