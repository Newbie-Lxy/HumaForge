"""U03 r3 ordered, contact-backed wheel traversal. Fail closed on missing evidence.
This module consumes physical measurements, never policy-visible answer states.
Unit fixtures are protocol tests, not claims of a successful robot trajectory.
"""
import math
WHEELS=tuple('wheel_'+str(i) for i in range(4))
class U03Monitor:
 def __init__(self,max_gap=.025):self.max_gap=max_gap;self.reset()
 def reset(self):
  self.last_t=None;self.phase={w:0 for w in WHEELS};self.started={w:False for w in WHEELS};self.invalid=None;self.stable_since=None;self.used=[False,False];self.last=None
 def update(self,f):
  try:
   needed={'t','wheel_contacts','wheel_x','board_supported','board_ids','cargo_retained','cart_in_goal','cart_upright','cart_speed','hands_released','illegal_lift','state_writes','free_cart','evidence_source'}
   if needed-f.keys():raise ValueError('missing physical evidence: '+str(sorted(needed-f.keys())))
   t=float(f['t'])
   if not math.isfinite(t):raise ValueError('nonfinite timestamp')
   if self.last_t is not None and not 0<t-self.last_t<=self.max_gap+1e-8:raise ValueError('contact sampling gap or nonmonotonic time')
   if f['evidence_source'] not in ['physx_contact_sensor_v1','synthetic_protocol_test']:raise ValueError('unrecognized contact provenance')
   if set(f['wheel_contacts'])!=set(WHEELS) or set(f['wheel_x'])!=set(WHEELS):raise ValueError('four individual wheel identities required')
   if len(f['board_ids'])!=2 or len(set(f['board_ids']))!=2:raise ValueError('two distinct boards required')
   if f['state_writes'] or not f['free_cart']:self.invalid='pose write or world-fixed cart'
   if f['illegal_lift']:self.invalid='wheel traversal bypass by lifting'
   if not f['cargo_retained']:self.invalid='cargo removed or lost'
   for w in WHEELS:
    c=f['wheel_contacts'][w];x=float(f['wheel_x'][w]);p=self.phase[w]
    if not math.isfinite(x) or not {'ground','entrance','platform','exit'}<=c.keys():raise ValueError('incomplete wheel contact measurements')
    if any(not math.isfinite(float(v)) or v<0 for v in c.values()):raise ValueError('invalid normal force')
    hit=lambda name:c[name]>.05
    if p==0:
     if hit('ground') and x<3.35:self.started[w]=True
     if self.started[w] and hit('entrance') and f['board_supported'][0] and x<3.4:self.phase[w]=1
    elif p==1:
     if not f['board_supported'][0]:self.phase[w]=0
     elif hit('platform') and 3.35<=x<=5.55:self.phase[w]=2;self.used[0]=True
    elif p==2:
     if hit('exit') and f['board_supported'][1] and x>5.45:self.phase[w]=3
    elif p==3:
     if not f['board_supported'][1]:self.phase[w]=2
     elif hit('ground') and x>5.55:self.phase[w]=4;self.used[1]=True
   chain=all(p==4 for p in self.phase.values())
   final=chain and f['cart_in_goal'] and f['cart_upright'] and f['cart_speed']<.03 and f['hands_released'] and all(f['wheel_contacts'][w]['ground']>.05 for w in WHEELS) and not self.invalid
   self.stable_since=(t if self.stable_since is None else self.stable_since) if final else None
   success=self.stable_since is not None and t-self.stable_since>=2-1e-8
   groups=[('wheel_0','wheel_1'),('wheel_2','wheel_3')]
   score=15*int(f['board_supported'][0] or self.used[0])+15*int(f['board_supported'][1] or self.used[1])+sum(12.5*all(self.phase[w]>=2 for w in g) for g in groups)+sum(12.5*all(self.phase[w]>=4 for w in g) for g in groups)+20*success
   self.last_t=t;self.last={'success':bool(success),'score':score,'phase':dict(self.phase),'invalid':self.invalid,'stable_s':0 if self.stable_since is None else t-self.stable_since,'scope':f['evidence_source'],'protocol':'U03-r3-ordered-wheel-contacts-v1'}
  except (ValueError,TypeError,KeyError) as e:
   self.invalid='evidence gap: '+str(e);self.last={'success':False,'score':0,'invalid':self.invalid,'phase':dict(self.phase),'protocol':'U03-r3-ordered-wheel-contacts-v1'}
  return self.last.copy()
