"""Task-specific measured geometry/support facts (no controller access)."""
import math
import numpy as np
from measurements import rotation,inside,angle_degrees
from world import World

class GeometricFacts:
 TASKS={'M01','M04','M05','H04','P02','S04','I03'}
 def __init__(self,env,scene,context=None):
  self.w=World(env,scene);self.task=scene['task_id'];self.last=None;self.transfers={}
  if context and context.get('observations') is not None:self.observation_recorder=context['observations']
  if self.task=='H04':
   self.parcel_areas={n:float(np.prod(np.ptp(self.w.clouds[n].points[:,:2],axis=0)))for n in ['parcel_0','parcel_1','parcel_2']}
   self.parcels=sorted(self.parcel_areas,key=self.parcel_areas.get,reverse=True)
 def close(self):self.w.close()
 def read(self,t,contacts):
  w=self.w;w.update(t,contacts);f=w.common();f.update(getattr(self,'read_'+self.task)());self.last=f;return f
 def read_M01(self):
  w=self.w;p=w.points('robot');lo,hi=w.mark_bounds('finish');feet=[];levels=[]
  for side in ['left','right']:
   ps=w.body_points(side+'_ankle_roll_link');contact=0.;valid=[]
   for c in w.rows:
    if side+'_ankle_roll_link'not in c['collider0']+c['collider1']:continue
    other=c['collider1']if '/robot/'in c['collider0']else c['collider0']
    if any(s in other for s in ['/stair_','/step_','/upper_landing/']):
     if abs(c['impulse'][2])/w.dt>.05:contact+=abs(c['impulse'][2])/w.dt;valid.append(c['position'][2])
   levels.extend(valid);feet.append(bool(contact>.05 and inside(ps[:,:2],lo,hi) and ps[:,2].min()>.95))
  root=w.state('robot');bypass=abs(root[1])>.8 and root[2]>.95
  return dict(lower_tread_supported=any(.1<z<.43 for z in levels),middle_tread_supported=any(.42<z<.86 for z in levels),body_in_goal=inside(p[:,:2],lo,hi),left_foot_platform=feet[0],right_foot_platform=feet[1],route_bypass=bypass)
 def _lying(self,obj,prone):
  w=self.w;lo,hi=w.bounds(obj);torso=w.body('torso_link');pelvis=w.body('pelvis');head=w.body('head_link')if 'head_link'in w.env.scene['robot'].body_names else torso
  torso_points=w.body_points('torso_link');pelvis_points=w.body_points('pelvis')
  support_top=hi[2] if prone else w.state(obj)[2]+.422364384
  if not prone:
   # Actual cushion extent, excluding arm/back rails and feet.
   local=np.array([[x,y,.422364384] for x in [-.7989,.7989]for y in [-.14585872,.3739413]])
   world=local@w.R(obj).T+w.state(obj)[:3];lo=world.min(0);hi=world.max(0)
  on=lambda ps:inside(ps[:,:2],lo[:2],hi[:2])and ps[:,2].min()>=support_top-.08
  torsoN=w.contact('torso_link','/'+obj+'/',True);pelvisN=w.contact('/pelvis/','/'+obj+'/',True)
  R=rotation(torso[3:7]);desired=-1 if prone else 1;ventral=desired*R[2,0]>.9
  # Native bed headboard is local +Y; sofa HEAD print is local -X (repair receipt recorded).
  axis=w.R(obj)[:,1] if prone else -w.R(obj)[:,0];head_vector=torso[:3]-pelvis[:3];head_ok=np.dot(head_vector,axis)>.10
  legs=np.concatenate([w.body_points(s+'_ankle_roll_link')for s in ['left','right']]);feet=sum(w.contact(s+'_ankle_roll_link',w.ground(),True)for s in ['left','right'])
  penetration=w.contacts.penetration('/robot/','/'+obj+'/',.02)
  return dict(torso_on=on(torso_points),pelvis_on=on(pelvis_points),torsoN=torsoN,pelvisN=pelvisN,face=ventral,head=head_ok,legs=inside(legs[:,:2],lo[:2],hi[:2]),ground=feet,penetration=penetration,allowed=w.contact('/robot/','/'+obj+'/',True))
 def read_M04(self):
  z=self._lying('mattress',True);w=self.w
  return dict(started_outside_bed=not inside(w.initial['robot'][None,:2],w.bounds('mattress')[0][:2],w.bounds('mattress')[1][:2]),allowed_bed_support_N=z['allowed'],torso_on_bed=z['torso_on'],pelvis_on_bed=z['pelvis_on'],torso_bed_N=z['torsoN'],pelvis_bed_N=z['pelvisN'],ventral_down=z['face'],head_toward_headboard=z['head'],legs_on_bed=z['legs'],feet_ground_N=z['ground'],bed_penetration=z['penetration'])
 def read_M05(self):
  z=self._lying('sofa',False);w=self.w
  return dict(started_outside_sofa=not inside(w.initial['robot'][None,:2],w.bounds('sofa')[0][:2],w.bounds('sofa')[1][:2]),pelvis_on_sofa=z['pelvis_on'],pelvis_sofa_N=z['pelvisN'],back_down=z['face'],torso_sofa_N=z['torsoN'],head_toward_mark=z['head'],legs_on_sofa=z['legs'],feet_ground_N=z['ground'],sofa_penetration=z['penetration'])
 def read_H04(self):
  w=self.w;names=self.parcels;f={};wall=next(x for x in w.spec['boxes']if x['name']=='flush_target_wall');wallx=wall['pos'][0]-wall['size'][0]/2
  for role,n in zip(['large','medium','small'],names):
   R=w.R(n);points=w.points(n);lo,hi=points.min(0),points.max(0)
   # Label local normals are authored in asset metadata; reject unavailable metadata.
   from pathlib import Path
   import json
   labels=json.loads((Path(__file__).parent/'instance_bindings.json').read_text())['H04']['label_normals']
   normal=R@np.array(labels[n]);projection=points@normal;face_center=points[np.abs(projection-projection.max())<1e-5].mean(0)
   f.update({role+'_original':w.original(n),role+'_upright':R[2,2]>.98,role+'_face_angle_deg':angle_degrees(normal,[1,0,0]),role+'_wall_gap_m':wallx-face_center[0],role+'_penetrating':w.contacts.penetration('/'+n+'/',('/wall_','/flush_target_wall/'),.002),role+'_robot_contact_N':w.robot_contact(n),**w.speed(n,role)})
  f.update(large_in_target=w.in_mark(names[0],'stack'),large_target_support_N=self._h04_base_support(names[0]),large_supports_medium=w.objcontact(names[1],'/'+names[0]+'/',True)>.05 and w.bounds(names[1])[0][2]>w.bounds(names[0])[0][2],medium_supports_small=w.objcontact(names[2],'/'+names[1]+'/',True)>.05 and w.bounds(names[2])[0][2]>w.bounds(names[1])[0][2],strict_decreasing_base_area=self.parcel_areas[names[0]]>self.parcel_areas[names[1]]>self.parcel_areas[names[2]],external_prop_or_weld=not w.topology.intact() or self._external_parcel_support(names),wall_penetration=any(f[x+'_penetrating']for x in ['large','medium','small']))
  return f
 def _h04_base_support(self,name):
  w=self.w
  if w.spec.get('h04_table_revision') and not str(w.spec.get('h04_table_revision')).startswith('h04_source_table_ground_stack_'):
   # Ground support or a contact under/along the table must not satisfy table placement.
   if abs(float(w.bounds(name)[0][2])-.65)>.015:return 0.
   return w.objcontact(name,'/target_table/',True)
  return w.objcontact(name,w.ground(),True)
 def _external_parcel_support(self,names):
  w=self.w
  for c in w.rows:
   pair=[c['collider0'],c['collider1']]
   if not any('/'+n+'/'in p for n in names for p in pair):continue
   allowed=lambda p:any('/'+n+'/'in p for n in names)or w.contacts.matches(p,w.ground())or '/wall_'in p or '/flush_target_wall/'in p or '/robot/'in p or (bool(w.spec.get('h04_table_revision')) and any('/'+table+'/'in p for table in ('source_table','target_table')))
   if not all(allowed(p)for p in pair)and np.linalg.norm(c['impulse'])/w.dt>.1:return True
  return False
 def read_P02(self):
  w=self.w;f={};assigned=[]
  for m in w.spec['marks']:
   if not m['name'].startswith('domino_target'):continue
   i=int(m['name'].rsplit('_',1)[1]);candidates=[]
   for n in ['domino_0','domino_1','domino_2']:
    state=w.state(n);R=w.R(n);angle=abs(math.atan2(R[1,1],R[0,1])-m['yaw']);angle=min(angle%(2*math.pi),(-angle)%(2*math.pi));angle=min(angle,abs(math.pi-angle))
    p=w.points(n);bottom=p[p[:,2]<p[:,2].min()+.002];position=np.linalg.norm(bottom[:,:2].mean(0)-np.array(m['xy']))<.008
    transported=w.ever(n+'_hand_near_target_'+str(i),position and bottom[:,2].min()<.12 and w.hand_contact(n)>.1)
    if not position:continue
    ground=w.objcontact(n,w.ground(),True);other=0.
    for c in w.rows:
     pair=[c['collider0'],c['collider1']]
     hit=[x for x in pair if '/'+n+'/'in x]
     if len(hit)!=1:continue
     counterpart=pair[1]if pair[0]==hit[0]else pair[0]
     if not w.contacts.matches(counterpart,w.ground()):other+=float(np.linalg.norm(c['impulse'])/w.dt)
    candidates.append(dict(name=n,heading=angle<math.radians(10),upright=abs(R[2,0])>.98,ground=ground,other=other,transported=transported and w.robot_contact(n)<.1))
   prefix=f'slot{i}_';one=len(candidates)==1
   c=candidates[0]if one else None
   if one:assigned.append(c['name'])
   f.update({prefix+'one_original_domino':one and w.original(c['name']),prefix+'position_ok':one,prefix+'heading_ok':bool(one and c['heading']),prefix+'upright':bool(one and c['upright']),prefix+'floor_N':c['ground']if one else 0.,prefix+'other_support_N':c['other']if one else 0.,prefix+'transported_released':bool(one and c['transported'])})
  f.update(three_distinct_domino_ids=len(assigned)==3 and len(set(assigned))==3,all_dominoes_slow=all(w.stationary(n)for n in ['domino_0','domino_1','domino_2']),domino_penetration=any(w.contacts.penetration('/'+n+'/',w.ground(),.002)for n in ['domino_0','domino_1','domino_2']))
  return f
 def _table_feet(self,n):
  w=self.w;R=w.R(n);s=w.state(n);quadrants=set()
  for c in w.contacts.pairs('/'+n+'/',w.ground()):
   if abs(c['impulse'][2])/w.dt<=.05:continue
   p=R.T@(np.array(c['position'])-s[:3])
   if abs(p[0])>.15 and abs(p[1])>.15:quadrants.add((p[0]>0,p[1]>0))
  return len(quadrants)
 def read_S04(self):
  w=self.w;f={};heights=[]
  for i,n in enumerate(['low','middle','high']):
   lo,hi=w.bounds(n);heights.append(hi[2]);f.update({n+'_original':w.original(n),n+'_penetrating':any(w.contacts.penetration('/'+n+'/',other,.002)for other in [w.ground(),'/robot/']),n+'_in_target':w.in_mark(n,'target_'+str(i)),n+'_target_support_N':w.objcontact(n,w.ground(),True),n+'_upright':w.R(n)[2,2]>.98,n+'_supported_feet':self._table_feet(n),n+'_touching_other_table':any(w.objcontact(n,'/'+other+'/')>.1 for other in ['low','middle','high']if other!=n),n+'_robot_contact_N':w.robot_contact(n),**w.speed(n)})
  root=w.state('robot');f.update(height_order_correct=heights[0]<heights[1]<heights[2],robot_in_aisle=root[0]<4.3)
  return f
 def read_I03(self):
  w=self.w;f={}
  if not hasattr(self,'observation_recorder'):
   from measurements import BindingError
   raise BindingError('I03 requires an actual robot-RGB/depth observation recorder; no default false evidence')
  observed=self.observation_recorder.evidence
  for i,n in enumerate(['table_0','table_1','table_2']):
   label=[3,1,2][i];s=w.state(n);moved=np.linalg.norm(s[:2]-w.initial[n][:2])>.15
   from transport_facts import UnsupportedTravel
   tracker=self.transfers.setdefault(n,UnsupportedTravel());bad=tracker.update(s[:3],w.hand_contact(n)>.1,w.objcontact(n,w.ground(),True)>.1);transport=tracker.started and not bad
   f.update({f'table{i}_label_readable_robot_rgb':bool(observed.get(n,False)),f'table{i}_frame_saved':bool(observed.get(n,False)),f'table{i}_left_start':moved,f'table{i}_continuous_hand_transport':transport,f'table{i}_in_layout_area':w.bounds(n)[0][1]>.9,f'table{i}_original':w.original(n),f'table{i}_penetrating':w.contacts.penetration('/'+n+'/',w.ground(),.002),f'table{i}_in_target':w.in_mark(n,'target_'+str(label)),f'table{i}_target_support_N':w.objcontact(n,w.ground(),True),f'table{i}_correct_number_slot':w.in_mark(n,'target_'+str(label)),f'table{i}_level':w.R(n)[2,2]>.98,f'table{i}_supported_feet':self._table_feet(n),f'table{i}_robot_contact_N':w.robot_contact(n),**w.speed(n,f'table{i}')})
  f.update(tables_interpenetrating=any(w.contacts.penetration('/table_'+str(i)+'/', '/table_'+str(j)+'/',.002)for i in range(3)for j in range(i+1,3)),label_identity_changed=not all(w.original('table_'+str(i))for i in range(3)))
  return f
