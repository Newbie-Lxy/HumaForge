"""U03 four individual native wheels, two supported boards, ordered traversal.
The existing local monitor remains untouched. This reader independently binds
its sequence to the new rules; it never awards ramp use from cart root height.
"""
import numpy as np
from world import World
from support import ImpulseSupport

class RampFacts:
 def __init__(self,env,scene):
  self.w=World(env,scene);self.cart=env.scene['cart'];self.ids={n:i for i,n in enumerate(self.cart.body_names)}
  self.phase=[0]*4;self.low=[False]*4;self.roles=[0,1];self.role_frozen=False;self.windows={};self.patches={};self.bypass=False
 def close(self):self.w.close()
 def avg(self,key,value,gap=0.):
  w=self.w;return self.windows.setdefault(key,ImpulseSupport()).update(w.t,w.dt,value,gap)
 def read(self,t,rows):
  w=self.w;w.update(t,rows);f=w.common();supported={};candidate={}
  for i in range(2):
   n='bridge_'+str(i);pts=w.points(n);grows=list(w.contacts.pairs(w.selector(n),w.ground()));prows=list(w.contacts.pairs(w.selector(n),'/raised_platform/'))
   gf=sum(abs(c['impulse'][2])/w.dt for c in grows if abs(c['position'][2])<.025)
   pf=sum(abs(c['impulse'][2])/w.dt for c in prows if abs(c['position'][2]-.25)<.025)
   # Preserve the actual contact patch in the moving board frame. Bounding
   # corners halfway up a tilted board are not its supported end points.
   def patch_force(key,contacts,plane,raw):
    valid=[c for c in contacts if abs(c['position'][2]-plane)<.025 and abs(c['impulse'][2])/w.dt>.05]
    if valid:
     point=np.array(min(valid,key=lambda c:abs(c['position'][2]-plane))['position'])
     self.patches[key]=(point-w.state(n)[:3])@w.R(n)
    gap=float((self.patches[key]@w.R(n).T+w.state(n)[:3])[2]-plane)if key in self.patches else 1.
    return self.avg(key,raw,gap)
   floor=patch_force(n+'_floor',grows,0.,gf);platform=patch_force(n+'_platform',prows,.25,pf)
   entry=w.state(n)[0]<4.45
   supported[i]=floor>.05 and platform>.05
   if supported[i]:candidate[0 if entry else 1]=i
  if not self.role_frozen:
   if 0 in candidate:self.roles=[candidate[0],1-candidate[0]]
   elif 1 in candidate:self.roles=[1-candidate[1],candidate[1]]
  support=[supported[self.roles[k]]and candidate.get(k)==self.roles[k]for k in [0,1]]
  states=self.cart.data.body_state_w[0].cpu().numpy();total=[];platform_present=[]
  for i in range(4):
   n='wheel_'+str(i);selector=w.selector('cart')+n+'/';s=states[self.ids[n]];x=float(s[0]);hits={}
   for key,other in [('ground',w.ground()),('entry',w.selector('bridge_'+str(self.roles[0]))),('platform','/raised_platform/'),('exit',w.selector('bridge_'+str(self.roles[1])))]:
    hits[key]=w.contact(selector,other,True)>.05
   total.append(any(hits.values()));p=self.phase[i]
   if p==0:
    if hits['ground']and x<3.35:self.low[i]=True
    if self.low[i]and hits['entry']and support[0]and x<3.40:self.phase[i]=1;self.role_frozen=True
    elif hits['platform']:self.bypass=True
   elif p==1:
    if not support[0]:self.phase[i]=0
    elif hits['platform']and 3.35<=x<=5.55:self.phase[i]=2
   elif p==2:
    if hits['exit']and support[1]and x>5.45:self.phase[i]=3
   elif p==3:
    if not support[1]:self.phase[i]=2
    elif hits['ground']and x>5.55:self.phase[i]=4
   if hits['ground']and x>5.55 and self.phase[i]<4:self.bypass=True
   f.update({f'wheel{i}_entry_low_ground':hits['ground']and x<3.35,f'wheel{i}_on_entry_board':hits['entry']and self.phase[i]>=1,
    f'wheel{i}_on_platform':hits['platform']and self.phase[i]>=2,f'wheel{i}_on_exit_board':hits['exit']and self.phase[i]>=3,
    f'wheel{i}_exit_low_ground':hits['ground']and x>5.55 and self.phase[i]>=4,f'wheel{i}_phase':self.phase[i],f'wheel{i}_x_m':x})
  cartstate=w.state('cart');cargo=(states[self.ids['secured_load'],:3]-cartstate[:3])@w.R('cart')
  air=w.held('cart_air',not any(total),.15)
  f.update(entry_board_supported=support[0],exit_board_supported=support[1],entry_current_traversal_valid=support[0],exit_current_traversal_valid=support[1],boards_distinct=self.roles[0]!=self.roles[1],
   cargo_retained=np.linalg.norm(cargo-[0,-.1,.204])<.03,cart_full_in_goal=w.in_mark('cart','parking'),cart_upright=w.R('cart')[2,2]>.95,
   all_wheels_supported=all(total),cart_robot_contact_N=w.robot_contact('cart'),**w.speed('cart'),cart_lifted=air and cartstate[2]>.30,
   wheel_route_bypass=self.bypass or abs(cartstate[1])>w.spec['room'][1]/2 or self.cart.is_fixed_base)
  return f
