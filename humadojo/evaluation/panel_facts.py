"""I01: actual back-pin observation, transport and each native mounting pin."""
import numpy as np
from native_facts import NativeFacts
from measurements import rotation,BindingError

class PanelFacts(NativeFacts):
 TASKS={'I01'}
 def __init__(self,*a,**kw):
  super().__init__(*a,**kw)
  self.entry={};self.previous={};self.targets=np.array([[-.06,.385],[.06,.385],[-.06,.265]])
  self.pin_indices={}
  for letter in 'abc':
   cloud=self.w.clouds['panel_'+letter];groups=[]
   for i in range(3):
    indices=[k for k,p in enumerate(cloud.paths)if p.rsplit('/',1)[-1]in ['col_'+str(5+2*i),'col_'+str(6+2*i)]]
    if len(indices)!=2:raise BindingError('Native panel pin colliders not found')
    groups.append((indices,tuple(cloud.paths[k]for k in indices)))
   self.pin_indices[letter]=groups
 def read_I01(self):
  w=self.w;origin,R=self.fixed_pose('receiver');f={};near=[];panel_names=['panel_'+x for x in 'abc']
  for i,n in enumerate(panel_names):
   obs=self.observed('panel'+str(i))if self.context.get('observations')else False;held=self.hand(n);support=w.objcontact(n,('/inspection_bench/','/panel_rest_','/receiver/'),True)>.05
   transport,bad=self.transport(n,held,support);local=(w.state(n)[:3]-origin)@R;at=np.linalg.norm(local-[0,.004,.100])<.15
   if at:near.append(i)
   f.update({f'panel{i}_three_pins_readable_in_robot_rgb':obs,f'panel{i}_actual_frame_saved':obs,f'panel{i}_left_source_by_hand':w.ever(n+'_take',held and self.moved(n,.03)),f'panel{i}_continuous_transport':transport and not bad,f'panel{i}_at_receiver':at})
  selected=near[0]if len(near)==1 else -1;f.update(selected_panel_index=selected,correct_panel_index=0,selected_is_correct=selected==0)
  n=panel_names[selected]if selected>=0 else None
  for i in range(3):
   seated=False;support=0.;penetration=False
   if n:
    letter='abc'[selected];indices,paths=self.pin_indices[letter][i];cloud=w.clouds[n];world=w.points(n);parts=[world[k*8:(k+1)*8]for k in indices];local=[(p-origin)@R for p in parts]
    # Neck is col5/7/9; head is the succeeding native collider.
    neck,head=local;center=(neck.min(0)+neck.max(0))/2;head_y=float(head[:,1].mean());key=(selected,i);prev=self.previous.get(key)
    if prev is not None and prev>=0 and head_y<0 and np.linalg.norm(center[[0,2]]-(self.targets[i]+[0,.015]))<.002:self.entry[key]=True
    if head[:,1].min()>.003:self.entry[key]=False
    self.previous[key]=head_y
    seated=bool(self.entry.get(key)and abs(center[0]-self.targets[i,0])<.0004 and abs(center[2]-self.targets[i,1])<.002 and head[:,1].max()<-.001 and neck[:,1].min()<0<neck[:,1].max())
    support=self.avg(n+'_pin'+str(i),w.contact(paths,'/receiver/',True));penetration=w.contacts.penetration(paths,'/receiver/',.0005)
   f.update({f'pin{i}_narrow_slot_seated':seated,f'pin{i}_slot_support_N':support,f'pin{i}_penetrating':penetration})
  others=[]
  for i,p in enumerate(panel_names):
   if i==selected:continue
   initial=w.initial[p];s=w.state(p);alignment=abs(float(np.dot(s[3:7],initial[3:7])))>.999
   others.append(np.linalg.norm(s[:3]-initial[:3])<.03 and alignment and w.objcontact(p,('/inspection_bench/','/panel_rest_'),True)>.05)
  f.update(other_panels_on_source=selected>=0 and all(others),selected_panel_robot_contact_N=w.robot_contact(n)if n else 0.,selected_panel_speed_m_s=np.linalg.norm(w.state(n)[7:10])if n else 0.,selected_panel_angular_rad_s=np.linalg.norm(w.state(n)[10:13])if n else 0.,object_or_wall_penetration=any(w.contacts.penetration('/'+p+'/',('/receiver/','/wall_'),.002)for p in panel_names))
  return f
