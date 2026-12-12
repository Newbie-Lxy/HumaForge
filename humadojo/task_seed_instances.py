"""Deterministic task instances for the three official benchmark seeds.

The seed is an instance selector, not an unbounded physics randomizer. Every
variant changes a declared action-relevant initial condition inside a small
validated envelope while keeping asset identity, dimensions, mass and scoring
semantics fixed.
"""
import hashlib, math
from copy import deepcopy

REVISION = 'seed-instances-20261107-r1'
OFFICIAL_SEEDS = (1001, 1002, 1003)
# Legacy design numbers remain readable for old previews; new formal bundles use 1001..1003.
ALIASES = {101: 1001, 202: 1002, 303: 1003}

def variant(seed):
    seed = int(seed)
    canonical = ALIASES.get(seed, seed)
    if canonical in OFFICIAL_SEEDS:
        return OFFICIAL_SEEDS.index(canonical), canonical
    digest = hashlib.sha256(f'autobenchmark-instance-v1:{seed}'.encode()).digest()
    return digest[0] % 3, canonical

def _obj(s, name):
    return next((o for o in s.get('objects', []) if o.get('name') == name), None)

def _move(o, dx=0., dy=0., dyaw=0.):
    if not o: return
    p=list(o.get('pos', (0, 0, 0))); p[0]+=dx; p[1]+=dy; o['pos']=p
    if 'yaw' in o: o['yaw']=float(o.get('yaw', 0.))+dyaw

def _swap_positions(s, names):
    os=[_obj(s,n) for n in names]
    if any(o is None for o in os): return
    poses=[deepcopy(o['pos']) for o in os]
    yaws=[o.get('yaw',0.) for o in os]
    for o,p,y in zip(os, poses[1:]+poses[:1], yaws[1:]+yaws[:1]):
        o['pos']=p; o['yaw']=y

def _mark(s, name, dx=0., dy=0., dyaw=0.):
    for m in s.get('marks', []):
        if m.get('name') == name:
            x,y=m['xy'];m['xy']=(x+dx,y+dy)
            if 'yaw' in m:m['yaw']=m.get('yaw',0.)+dyaw
            return

def _label(s, text, dx=0., dy=0.):
    for m in s.get('labels', []):
        if m.get('text') == text and 'pos' in m:
            p=list(m['pos']);p[0]+=dx;p[1]+=dy;m['pos']=p

def _robot(s, dy=0., dyaw=0.):
    r=list(s.get('robot',[0,0,.793]));r[1]+=dy;s['robot']=r;s['robot_yaw']=float(s.get('robot_yaw',0.))+dyaw

def _box_shift(s, prefix, dx=0., dy=0.):
    for b in s.get('boxes', []):
        if b.get('name','').startswith(prefix):
            p=list(b['pos']);p[0]+=dx;p[1]+=dy;b['pos']=p

def _set_instance(s, idx, seed, factors):
    canonical=ALIASES.get(int(seed), int(seed))
    s['seed']=int(seed)
    s['instance_id']=f'E{idx+1}'
    s['instance_revision']=REVISION
    s['instance_parameters']={'official_seed':canonical,'variant_index':idx,'factors':factors,'scope':'formal_instance_selector'}
    s.setdefault('notes',[]).append('Seed instance '+str(canonical)+' / E'+str(idx+1)+' applies bounded action-relevant variation; mass, dimensions, asset identity and scoring semantics unchanged.')
    return s

def apply(s):
    t=s['task_id'];idx,canonical=variant(s.get('seed',1001));factors=[]
    # E1/1001 is the already reviewed baseline geometry.  Keep it byte-for-byte
    # at this layer so adopting the official seed names does not silently move
    # the accepted preview.  E2/E3 add the bounded alternatives below.
    if idx == 0:
        return _set_instance(s, idx, canonical, ['reviewed baseline initial condition'])
    if t=='C01':
        _robot(s, idx*.06, idx*math.radians(3));
        _move(_obj(s,'chair'), dy=idx*.08, dyaw=(idx==2)*math.radians(8));_move(_obj(s,'box'), dx=idx*.10);factors=['chair approach offset and box pickup offset']
    elif t=='C02':
        if idx==1:_swap_positions(s,['carton','bottle'])
        elif idx==2:_move(_obj(s,'carton'),dx=.08,dy=-.06);_move(_obj(s,'bottle'),dx=-.08,dy=.06)
        factors=['two-item pickup order/initial placement']
    elif t=='C03':
        _move(_obj(s,'transport_box'),dx=idx*.15,dy=idx*.05,dyaw=idx*math.radians(8));_robot(s,idx*.06,idx*math.radians(3));factors=['box initial offset and approach heading']
    elif t=='C04':
        _robot(s,idx*.07,idx*math.radians(4));factors=['scene-seeded public pedal permutation']
    elif t=='H01':
        _move(_obj(s,'book'),dx=idx*.10,dy=idx*.05);_move(_obj(s,'basketball'),dx=(-idx)*.06,dy=idx*.06);factors=['book and ball initial placement']
    elif t=='H02':
        _swap_positions(s,['waste_0','waste_1']) if idx==1 else None
        if idx==2:
            _move(_obj(s,'waste_2'),dx=.10,dy=-.06);_move(_obj(s,'waste_3'),dx=-.10,dy=.06)
        _robot(s,idx*.06,idx*math.radians(4));factors=['waste arrangement along the real stairwell']
    elif t=='H03':
        _move(_obj(s,'new_A'),dx=idx*.08,dy=idx*.04);_move(_obj(s,'new_B'),dx=(-idx)*.08,dy=idx*.04);_robot(s,idx*.05,idx*math.radians(4));factors=['replacement-sign pickup positions']
    elif t=='H04':
        if idx==1:_swap_positions(s,['parcel_0','parcel_1'])
        elif idx==2:_swap_positions(s,['parcel_0','parcel_2'])
        factors=['parcel identity/position permutation']
    elif t=='H05':
        _move(_obj(s,'wheelchair'),dy=idx*.06,dyaw=idx*math.radians(8));
        if idx==1:_swap_positions(s,['debris_0','debris_1'])
        elif idx==2:_move(_obj(s,'debris_0'),dx=.10,dy=-.06);_move(_obj(s,'debris_1'),dx=-.10,dy=.06)
        factors=['wheelchair approach yaw and cleanup placement; both brakes remain initially released']
    elif t=='I01':
        # Keep panel identity fixed (panel_a remains correct) but move it among the three source slots.
        if idx==1:_swap_positions(s,['panel_a','panel_b'])
        elif idx==2:_swap_positions(s,['panel_a','panel_c'])
        _robot(s,idx*.06,idx*math.radians(3));factors=['correct panel source position']
    elif t=='I02':
        _move(_obj(s,'wheelchair'),dx=idx*.10,dy=idx*.06,dyaw=idx*math.radians(6));_robot(s,idx*.06,idx*math.radians(4));factors=['wheelchair start pose; both brakes remain initially released']
    elif t=='I03':
        if idx==1:_swap_positions(s,['table_0','table_1'])
        elif idx==2:_swap_positions(s,['table_0','table_2'])
        _robot(s,idx*.06,idx*math.radians(3));factors=['numbered-table source position permutation']
    elif t=='I04':
        if idx==1:_swap_positions(s,['red_flag','blue_flag'])
        elif idx==2:_move(_obj(s,'red_flag'),dx=.06);_move(_obj(s,'blue_flag'),dx=-.06)
        _robot(s,idx*.05,idx*math.radians(3));factors=['flag pickup position/orientation']
    elif t=='M01':
        _robot(s,idx*.08,idx*math.radians(5));factors=['stair approach lateral offset and heading']
    elif t=='M02':
        _robot(s,idx*.08,idx*math.radians(5));factors=['trench approach side and heading']
    elif t=='M03':
        _robot(s,idx*.08,idx*math.radians(5));
        if idx==1:_box_shift(s,'facility_1',dy=.08);_box_shift(s,'facility_3',dy=-.08)
        elif idx==2:_box_shift(s,'facility_2',dy=.08);_box_shift(s,'facility_4',dy=-.08)
        # Keep obstacle_aabbs in lockstep with the visible colliders.
        if s.get('obstacle_aabbs_xy'):
            for j in ([1,3] if idx==1 else [2,4] if idx==2 else []):
                delta=(.08 if j in [1,2] else -.08)
                s['obstacle_aabbs_xy'][j][2] += delta
                s['obstacle_aabbs_xy'][j][3] += delta
        factors=['bounded alternating obstacle-side offsets and approach heading']
    elif t=='M04':
        for n in ['bed','mattress']:_move(_obj(s,n),dy=idx*.08)
        _robot(s,idx*.08,idx*math.radians(4));factors=['bed lateral placement and approach heading']
    elif t=='M05':
        _move(_obj(s,'sofa'),dy=idx*.08,dyaw=idx*math.radians(5));_robot(s,idx*.06,idx*math.radians(4));factors=['sofa orientation/approach heading']
    elif t=='P01':
        _move(_obj(s,'display_plug'),dx=idx*.035,dy=idx*.025,dyaw=idx*math.radians(8));_move(_obj(s,'lamp_plug'),dx=(-idx)*.035,dy=idx*.025,dyaw=(-idx)*math.radians(8));_robot(s,idx*.06,idx*math.radians(4));factors=['two plug initial pose/orientation']
    elif t=='P02':
        for i,m in enumerate([m for m in s.get('marks',[]) if m.get('name','').startswith('domino_target_')]):
            m['yaw']=m.get('yaw',0.)+idx*math.radians(6);m['xy']=(m['xy'][0],m['xy'][1]+idx*.04)
        _robot(s,idx*.06,idx*math.radians(4));factors=['target orientation/row offset']
    elif t=='P03':
        for i in range(4):
            o=_obj(s,'screw_'+str(i));_move(o,dy=idx*.025);o['pos'][2]+=idx*.006
        _robot(s,idx*.06,idx*math.radians(4));factors=['screw insertion depth and tool approach']
    elif t=='P04':
        _move(_obj(s,'ladder'),dx=idx*.08,dy=idx*.05,dyaw=idx*math.radians(5));_move(_obj(s,'new_bulb'),dx=idx*.08);_robot(s,idx*.05,idx*math.radians(4));factors=['ladder placement and replacement-bulb slot']
    elif t=='S01':
        if idx==1:
            _move(_obj(s,'low_shelf'),dy=.08);_move(_obj(s,'high_shelf'),dy=0.);_move(_obj(s,'target_box'),dy=.08)
        elif idx==2:_move(_obj(s,'target_box'),dy=.08,dyaw=math.radians(8))
        _robot(s,idx*.07,idx*math.radians(5));factors=['low/high shelf relation and box initial pose']
    elif t=='S02':
        _move(_obj(s,'board'),dy=idx*.10,dyaw=idx*math.radians(8));_robot(s,idx*.08,idx*math.radians(5));factors=['board initial yaw/lateral carry approach']
    elif t=='S03':
        _move(_obj(s,'cart'),dy=idx*.08,dyaw=idx*math.radians(5));_robot(s,idx*.07,idx*math.radians(5));factors=['cart initial yaw and handle approach']
    elif t=='S04':
        if idx==1:_swap_positions(s,['low','middle'])
        elif idx==2:_swap_positions(s,['low','high'])
        _robot(s,idx*.06,idx*math.radians(4));factors=['three-table initial arrangement']
    elif t=='U01':
        _move(_obj(s,'suitcase'),dx=idx*.08,dy=idx*.05,dyaw=idx*math.radians(8));_robot(s,idx*.06,idx*math.radians(4));factors=['suitcase initial yaw/offset']
    elif t=='U02':
        _move(_obj(s,'partition'),dx=idx*.08,dy=idx*.05,dyaw=idx*math.radians(5));_robot(s,idx*.06,idx*math.radians(4));factors=['folded partition approach pose']
    elif t=='U03':
        _move(_obj(s,'cart'),dx=idx*.08,dy=idx*.05,dyaw=idx*math.radians(5));
        for n in ['bridge_0','bridge_1']:_move(_obj(s,n),dy=idx*.05,dyaw=idx*math.radians(5))
        _robot(s,idx*.06,idx*math.radians(4));factors=['board/cart initial pose for bridge construction']
    elif t=='U04':
        _move(_obj(s,'laptop'),dx=idx*.06,dy=idx*.04);_move(_obj(s,'bed'),dy=idx*.04);_robot(s,idx*.06,idx*math.radians(4));factors=['laptop/garment work-area initial offset']
    else:
        _robot(s,idx*.06,idx*math.radians(4));factors=['bounded approach pose']
    return _set_instance(s, idx, canonical, factors)
