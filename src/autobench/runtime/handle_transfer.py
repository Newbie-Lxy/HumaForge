"""Handle-only manipulation evidence, sampled from actual PhysX collider reports.

No body state writes or attachments. Pure replay consumes recorded state/contact
samples; controller phase never establishes a score predicate.
"""
import math
from autobench.scoring import StrictMonitor

IMPLEMENTATION='autobench.handle-transfer.v1'
RULE={'op':'all','rules':[{'op':'before','first':'handle_grasp','then':'lifted'},
    {'op':'before','first':'lifted','then':'supported'}, {'op':'forbid','key':'body_contact'},
    {'op':'hold','key':'stable_released','seconds':2.0}]}
RULE_V2={'op':'all','rules':[{'op':'before','first':'handle_grasp','then':'lifted'},
    {'op':'before','first':'lifted','then':'supported'}, {'op':'forbid','key':'body_contact'},
    {'op':'hold','key':'stable_released','seconds':3.0}]}
RULES={IMPLEMENTATION:RULE,'autobench.handle-transfer.v2':RULE_V2}

def magnitude(v):return math.sqrt(sum(float(x)**2 for x in v))

def evaluate(sample,binding):
    cup=binding['cup_entity'];support=binding['support_entity'];prefix='/'+cup+'/'
    left=right=body=robot_force=support_force=0.
    handles=set(binding['handle_collider_names'])
    for c in sample['contacts']:
        a,b=c['collider0'],c['collider1'];force=magnitude(c['impulse'])/sample['dt']
        if prefix in b:a,b=b,a
        if prefix not in a:continue
        if '/robot/' in b:
            robot_force+=force
            if a.rsplit('/',1)[-1] not in handles:body+=force
            elif 'left_inner_finger' in b:left+=force
            elif 'right_inner_finger' in b:right+=force
        elif '/'+support+'/' in b:support_force+=force
    state=sample['cup_state'];x,y,z=state[:3];w,qx,qy,qz=state[3:7]
    upright=1-2*(qx*qx+qy*qy)>=math.cos(math.radians(10))
    # Frozen source bounds relative to root, and support surface in world frame.
    bottom=z+binding['cup_bottom_local_z'];top=binding['support_height']
    xmin,xmax,ymin,ymax=binding['support_bounds_xy'];radius=binding['cup_radius']
    inside=xmin+radius<=x<=xmax-radius and ymin+radius<=y<=ymax-radius
    supported=inside and abs(bottom-top)<.015 and support_force>binding['cup_mass_kg']*9.81*.3
    clearance=min(magnitude([a-b for a,b in zip(tip,state[:3])]) for tip in sample['finger_centers'])-binding['cup_extent_radius']
    return {'handle_grasp':left>.1 and right>.1,'body_contact':body>.1,
        'lifted':bottom-binding['floor_z']>.03,
        'supported':supported,
        'stable_released':supported and upright and robot_force<.1 and clearance>=.03 and magnitude(state[7:10])<.02 and magnitude(state[10:13])<.1}

class HandleMonitor:
    def __init__(self,binding,dt,implementation=IMPLEMENTATION):
        self.binding=binding;self.dt=dt;self.monitor=StrictMonitor(RULES[implementation],max_gap_s=dt*1.01)
    def update(self,time_s,sample):
        predicates=evaluate(sample,self.binding)
        return {'predicates':predicates,'score':self.monitor.update(time_s,predicates)}

class ContactReports:
    def __init__(self):
        from omni.physx import get_physx_simulation_interface
        self.rows=[]
        self.interface=get_physx_simulation_interface()
    def _report(self,headers,data):
        from pxr import PhysicsSchemaTools
        for h in headers:
            a=str(PhysicsSchemaTools.intToSdfPath(h.collider0));b=str(PhysicsSchemaTools.intToSdfPath(h.collider1))
            for i in range(h.contact_data_offset,h.contact_data_offset+h.num_contact_data):
                d=data[i];self.rows.append({'collider0':a,'collider1':b,'position':list(d.position),'impulse':list(d.impulse),'separation':d.separation})
    def take(self):
        # IsaacLab advances physics without the Kit event dispatch loop. Read
        # this step's native buffer directly, rather than waiting for UI events.
        self.rows=[]
        result=self.interface.get_contact_report()
        self._report(result[0],result[1])
        return self.rows
