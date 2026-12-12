"""Identity-preserving carrier collection and actual top-mouth bin traversal."""
import numpy as np
from native_facts import NativeFacts
from measurements import inside
from cavity import NativeCavity

class WasteFacts(NativeFacts):
 TASKS={'C02','H02'}
 def __init__(self,*a,**kw):
  super().__init__(*a,**kw);self.sweep=self.scene['task_id']=='H02';self.names=['waste_'+str(i)for i in range(4)]if self.sweep else list(self.scene['waste_names']);self.carrier='pan_bucket'if self.sweep else'tray';self.grip='pan_handle'if self.sweep else'tray';self.loaded={};self.departed={};self.entered={};self.prev={};self.brush={};self.hand_hist={}
  if not self.sweep:
   assert self.names==['carton','bottle'] and 'can'not in [o['name']for o in self.scene['objects']], 'C02 requires two-item scene revision'
  self.bin=NativeCavity(self.assets/'pedal_bin.usda','body',lambda p:'tapered_hollow_shell'in p,[0,0,.4],.753)
 def read_C02(self):return self.waste()
 def read_H02(self):return self.waste()
 def waste(self):
  w=self.w;c=self.carrier;lid=self.q('pedal_bin','lid_hinge');pedal=self.q('pedal_bin','pedal_hinge');foot=self.force('pedal_bin',('left_ankle_roll_link','right_ankle_roll_link'),'pedal')>.1
  footopen=foot and pedal>.10 and lid<-.6;held=self.hand(self.grip);carrier_valid=[];f={};direct=False;kicked=False;thrown=False
  for i,n in enumerate(self.names):
   key=f'waste{i}';p=self.local(w.points(n),c)
   if self.sweep:inc=inside(p[:,:2],[-.1474,-.158],[.1474,.101],.002)and p[:,2].min()>=-.089
   else:inc=inside(p[:,:2],[-.255,-.17],[.255,.17],.002)and p[:,2].min()>=.005
   support=self.avg(n+'_carrier',w.objcontact(n,w.selector(c),True));inc=inc and support>.05
   hand=self.hand(n);self.hand_hist[n]=self.hand_hist.get(n,False)or hand
   if self.sweep and w.objcontact(n,'/long_brush/')>.05:self.brush[n]=w.t
   swept=self.sweep and n in self.brush and w.t-self.brush[n]<1.5
   if inc and (swept if self.sweep else self.hand_hist[n]):self.loaded[n]=True;self.departed[n]=False
   old=self.prev.get(n);bp=self.local(w.points(n),'pedal_bin','body');lowest=bp[:,2].min();inbin=self.bin.contains(bp)
   crossing=old is not None and old['bottom']>=.753 and lowest<.753 and inside(bp[:,:2],[-.225,-.235],[.225,.235])
   if old and old['carrier']and not inc:self.departed[n]=bool(held and old['valid_load'])
   # Require the current load to leave the carrier with the carrier itself held,
   # then cross the open mouth; an earlier collection cannot authorize hand dump.
   if crossing:
    legitimate=bool(self.loaded.get(n)and self.departed.get(n)and held and footopen and not hand)
    self.entered[n]=legitimate
    if not legitimate:direct=True
   if lowest>.758:self.entered[n]=False
   self.prev[n]=dict(bottom=lowest,carrier=inc,valid_load=bool(self.loaded.get(n)))
   carrier_valid.append(inc)
   kick=w.objcontact(n,('left_ankle_roll_link','right_ankle_roll_link'))>.1;kicked|=hand or kick
   if self.sweep:
    support_any=w.objcontact(n,w.ground()+('/stair_','/long_brush/',w.selector(c)),True)>.05
    if w.ever(n+'_disturbed',swept or kick or hand)and not support_any and np.linalg.norm(w.state(n)[7:10])>1.:thrown=True
   f.update({key+'_original':w.original(n),key+'_penetrating':w.contacts.penetration(w.selector(n),(w.selector(c),self.selector('pedal_bin','body')),.002),key+'_inside_'+('dustpan'if self.sweep else'tray'):inc,key+'_'+('dustpan'if self.sweep else'tray')+'_N':support,key+'_hand_transport':self.hand_hist[n],key+'_brush_impulse_to_carrier':swept or bool(self.loaded.get(n)),key+'_current_load_to_bin_mouth_crossing':bool(self.entered.get(n)),key+'_current_bin_entry_from_carrier':bool(self.entered.get(n)),key+'_inside_bin':inbin})
  if self.sweep:home=w.in_mark('long_brush','brush_return')and w.in_mark('pan_handle','pan_return')and w.in_mark('pan_bucket','pan_return');tools=['long_brush','pan_handle','pan_bucket']
  else:home=np.linalg.norm(w.state('tray')[:3]-w.initial['tray'][:3])<.08 and w.objcontact('tray','/tray_rack/',True)>.05;tools=['tray']
  if self.sweep and self.scene.get('tool_table_top_z_m') is not None:
   table_state=tool_table_state(w,float(self.scene['tool_table_top_z_m']))
   home=home and table_state['tools_on_original_table'];f.update(table_state)
  lid_hand=self.force('pedal_bin','/robot/','lid')>.1;lid_obj=self.force('pedal_bin',tuple(w.selector(n)for n in self.names+[c]),'lid')>.1
  f.update(carrier_hand_held=held,carrier_loaded=any(carrier_valid),foot_holds_bin_open=footopen,bin_upright=w.R('pedal_bin')[2,2]>.98,bin_lid_closed=abs(lid)<.0873,tools_home=home and all(w.stationary(n)for n in tools),carrier_empty=not any(carrier_valid),hands_released=all(w.robot_contact(n)<.1 for n in tools+self.names+['pedal_bin']),illegal_direct_dump=direct,hand_or_object_lid_open=(lid_hand or lid_obj)and abs(lid)>.1,bin_tipped=w.R('pedal_bin')[2,2]<.8)
  if self.sweep:f.update(both_original_tools_carried=w.ever('brush_taken',self.hand('long_brush'))and w.ever('pan_taken',held),tools_at_cleanup_area=w.state('long_brush')[0]>2 and w.state('pan_bucket')[0]>2,robot_lower_landing=w.bounds('robot')[1][0]<2.2,hand_pick_or_kick=kicked,thrown_down_stairs=thrown)
  return f


def tool_table_state(w,top):
 table='/h02_tool_table_top/'
 brush_support=w.objcontact('long_brush',table,True)
 pan_support=sum(w.objcontact(n,table,True) for n in ['pan_handle','pan_bucket'])
 above=all(w.bounds(n)[0][2]>=top-.01 for n in ['long_brush','pan_handle','pan_bucket'])
 return dict(brush_table_support_N=brush_support,pan_table_support_N=pan_support,tools_on_original_table=bool(above and brush_support>.05 and pan_support>.05))
