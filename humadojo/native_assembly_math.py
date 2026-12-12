"""Pure readout/control math; no CAD, simulation or scene writes."""
import math
import numpy as np

def R(q):
 w,x,y,z=np.asarray(q,float)/np.linalg.norm(q)
 return np.array([[1-2*(y*y+z*z),2*(x*y-z*w),2*(x*z+y*w)],[2*(x*y+z*w),1-2*(x*x+z*z),2*(y*z-x*w)],[2*(x*z-y*w),2*(y*z+x*w),1-2*(x*x+y*y)]])

def smooth(t,duration,start,end):
 u=float(np.clip(t/duration,0,1));s=10*u**3-15*u**4+6*u**5
 return start+(end-start)*s,(end-start)*(30*u*u-60*u**3+30*u**4)/duration if 0<u<1 else 0.

class JointMeter:
 def __init__(self,joints,coms):self.joints=joints;self.coms=coms;self.previous={};self.unwrapped={};self.maximum_increment=0.
 def measure(self,states):
  out={}
  for n,j in self.joints.items():
   i0,i1=j['i0'],j['i1'];s0,s1=states[i0],states[i1];r0,r1=R(s0[3:7]),R(s1[3:7]);f0=r0@R(j['localRot0_wxyz']);f1=r1@R(j['localRot1_wxyz']);axis=f0[:,2]
   assert j['axis']=='Z','Frozen USD joint frame axis'
   p0=s0[:3]+r0@j['localPos0'];p1=s1[:3]+r1@j['localPos1'];c0=s0[:3]+r0@self.coms[i0];c1=s1[:3]+r1@self.coms[i1];delta=p1-p0
   if j['kind']=='revolute':
    rel=f0.T@f1;raw=math.atan2(rel[1,0],rel[0,0]);dq=float(axis@(s1[10:13]-s0[10:13]))
    if n not in self.previous:self.unwrapped[n]=raw
    else:
     inc=(raw-self.previous[n]+math.pi)%(2*math.pi)-math.pi
     self.maximum_increment=max(self.maximum_increment,abs(inc));assert abs(inc)<math.pi/2,'Unobservable angular alias'
     self.unwrapped[n]+=inc
    self.previous[n]=raw;q=self.unwrapped[n];pivot=float(np.linalg.norm(delta))
   else:
    raw=q=float(axis@delta);v0=s0[7:10]+np.cross(s0[10:13],p0-c0);v1=s1[7:10]+np.cross(s1[10:13],p1-c1)
    dq=float(axis@(v1-v0)+np.cross(s0[10:13],axis)@delta);pivot=float(np.linalg.norm(delta-q*axis))
   out[n]=dict(q=float(q),raw_q=float(raw),dq=dq,axis=axis,p0=p0,p1=p1,pivot_error_m=pivot)
  return out

def passive(joints,measured,states,coms):
 forces=np.zeros((len(states),3));torques=np.zeros_like(forces);records={}
 for n,j in joints.items():
  v=measured[n];law=j['native_SI_law']
  damping=law.get('damping_open',law['damping']) if v['dq']>=0 else law.get('damping_close',law['damping'])
  if 'direction_smoothing' in law:
   opening=law['damping_open'];closing=law['damping_close']
   damping=(opening+closing)/2+(opening-closing)/2*math.tanh(v['dq']/law['direction_smoothing'])
  dissipative=-damping*v['dq']-law['frictionloss']*math.tanh(v['dq']/j.get('velocity_regularization',.001));e=-law['stiffness']*(v['q']-law['springref'])+dissipative
  i0,i1=j['i0'],j['i1'];axis=v['axis']
  if j['kind']=='revolute':torques[i1]+=e*axis;torques[i0]-=e*axis
  else:
   c0=states[i0][:3]+R(states[i0][3:7])@coms[i0];c1=states[i1][:3]+R(states[i1][3:7])@coms[i1];ff=e*axis
   forces[i1]+=ff;forces[i0]-=ff
   torques[i1]+=np.cross(v['p1']-c1,ff)
   torques[i0]+=np.cross(v['p0']-c0,-ff)+e*np.cross(axis,v['p1']-v['p0'])
  records[n]={'effort_SI':e,'q':v['q'],'dq':v['dq'],'dissipative_power_W':dissipative*v['dq']}
 return forces,torques,records
