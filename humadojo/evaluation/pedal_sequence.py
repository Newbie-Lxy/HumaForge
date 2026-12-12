"""Read-only sequence tracker: actual pedal travel/contact, one final confirmation."""
class PedalSequence:
 def __init__(self,order):
  if sorted(order)!=['brake','clutch','gas']:raise ValueError('C04 requires a public permutation of all three pedals')
  self.order=[['gas','brake','clutch'].index(n)for n in order]
  self.step=0;self.phase=0;self.pressed=[False]*3;self.released=[False]*3;self.confirmed=False
  self.wrong=False;self.simultaneous=False;self.wrong_effector=False;self.bad_confirm=False
 def update(self,angles,foot,hand,seat,button_rising,button_hand,button_foot=False):
  active=[q>.01 for q in angles];released=all(abs(q)<.004 for q in angles);expected=self.order[self.step]if self.step<3 else None
  self.simultaneous|=sum(active)>1
  self.wrong|=any(v and i!=expected for i,v in enumerate(active))
  self.wrong_effector|=any(q>.01 and h>.1 for q,h in zip(angles,hand))or button_foot
  if self.step<3:
   if self.phase==0 and seat and angles[expected]>=.058 and foot[expected]>.1 and sum(active)==1:
    self.pressed[self.step]=True;self.phase=1
   elif self.phase==1 and released:
    self.released[self.step]=True;self.step+=1;self.phase=0
  if button_rising:
   valid=self.step==3 and released and button_hand and seat
   self.bad_confirm|=not valid
   self.confirmed|=valid
  f=dict(final_hand_confirmation=self.confirmed,wrong_pedal=bool(self.wrong),simultaneous_pedals=bool(self.simultaneous),wrong_effector=bool(self.wrong_effector),out_of_order_confirmation=bool(self.bad_confirm))
  for i in range(3):f.update({f'sequence_step{i}_pressed':self.pressed[i],f'sequence_step{i}_released':self.released[i]})
  return f
