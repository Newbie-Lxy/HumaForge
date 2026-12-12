"""Root v3: binary task acceptance over scoped physical evidence obligations.

Public task compilation initially reuses the frozen v1 free-author task mappings.
The redesign changes evidence semantics and corrects mappings against public cards.
Pure function evaluate(config, trace); no files, labels, case IDs or evidence aliases.
"""
import math
import itertools

def AND(*v):
    return False if False in v else (None if None in v else True)
def OR(*v):
    return True if True in v else (None if None in v else False)
def NOT(v):
    return None if v is None else not v

def finite(v):
    return isinstance(v,(int,float)) and not isinstance(v,bool) and math.isfinite(v)

class Reader:
    def __init__(self,c,t):
        self.c=c; self.t=t; self.p=c['instance']['parameters'];self.h=c['instance']['measurement_thresholds'];self.missing=set()
        self.end=t.get('end_time');self.frames=[];self.events=[];self.active_operation=None;self.bad_events=False
        self.valid=finite(self.end) and 0<=self.end<=c['termination']['time_limit_s']
        if not self.valid:self.missing.add('valid evaluation horizon');return
        raw=t.get('frames',[])
        if not isinstance(raw,list):self.valid=False;return
        self.frames=sorted([f for f in raw if isinstance(f,dict) and finite(f.get('t')) and 0<=f['t']<=self.end],key=lambda f:f['t'])
        if len({f['t'] for f in self.frames})!=len(self.frames):self.valid=False
        self.cover=bool(self.frames and self.frames[0]['t']==0 and self.frames[-1]['t']==self.end)
        if not self.cover:self.missing.add('frames covering zero through exact end_time')
        for f in self.frames:
            for e in f.get('events',[]):
                a=e.get('t_start',f['t']);b=e.get('t_end',a)
                if finite(a) and finite(b) and 0<=a<=b<=min(self.end,f['t']) and e.get('validity','valid')=='valid':self.events.append((a,b,e))
                elif finite(a) and a>self.end:pass
                else:self.bad_events=True;self.missing.add('valid locally timed event evidence')
        self.events.sort(key=lambda x:(x[0],x[1]))
    def val(self,f,k,**ent):
        vals=[]
        for x in f.get('facts',[]):
            if (self.active_operation is None or not x.get('operation_id') or x.get('operation_id')==self.active_operation) and x.get('id')==k and all(x.get('entities',{}).get(r)==v for r,v in ent.items()):
                if x.get('validity','valid')!='valid' or x.get('value') is None:vals.append(None)
                else: vals.append(x.get('value'))
        if vals:
            if any(x is None for x in vals) or any(x!=vals[0] for x in vals):v=None
            else:v=vals[0]
        elif f.get('facts_complete') is True and k in {'entity_present','inside','contact','connected','separated','color_match','label_match','clamped','controlled_support','physical_state_write'}:v=False
        else:v=None
        if v is None:self.missing.add(k+':'+','.join(r+'='+str(v) for r,v in ent.items()))
        return v
    def q(self,f,k,s,op='eq',n=True,**ent):
        v=self.val(f,k,subject=s,**ent)
        if v is None:return None
        if op=='eq':return v==n
        if not finite(v):self.missing.add('numeric '+k+':'+s);return None
        if op=='le':return v<=n
        if op=='ge':return v>=n
        if op=='gt':return v>n
        if op=='absle':return abs(v)<=n
    def inside(self,f,s,r):return self.q(f,'inside',s,region=r)
    def sup(self,f,s,r):return self.q(f,'support_force_n',s,'gt',self.h['support_force_min_n'],surface=r)
    def touch(self,f,a,b):
        # A symmetric relation is one observation, not two independent predicates.
        xs=[x for x in f.get('facts',[]) if x.get('id')=='contact'
            and {x.get('entities',{}).get('subject'),x.get('entities',{}).get('object')}=={a,b}]
        if not xs:
            force=self.force(f,a,b)
            if force is not None:return force>0
            if f.get('facts_complete') is True:return False
            self.missing.add('contact:'+a+','+b);return None
        vs=[x.get('value') if x.get('validity','valid')=='valid' else None for x in xs]
        if any(v is None for v in vs) or any(v!=vs[0] for v in vs):
            self.missing.add('contact:'+a+','+b);return None
        return vs[0] if isinstance(vs[0],bool) else None
    def held(self,f,s):return OR(*(self.touch(f,h,s) for h in ['left_hand','right_hand']))
    def release(self,f,s):
        def hand(h):
            force=self.force(f,h,s)
            return force<=self.h['released_contact_force_max_n'] if force is not None else NOT(self.touch(f,h,s))
        return AND(*(hand(h) for h in ['left_hand','right_hand']))
    def force(self,f,a,b):
        xs=[x for x in f.get('facts',[]) if x.get('id')=='contact_force_n'
            and {x.get('entities',{}).get('subject'),x.get('entities',{}).get('object')}=={a,b}]
        vs=[x.get('value') if x.get('validity','valid')=='valid' else None for x in xs]
        if not vs or not all(finite(v) for v in vs) or any(v!=vs[0] for v in vs):return None
        return vs[0]
    def upright(self,f,s):return self.q(f,'angle_deg',s,'le',self.h['upright_axis_max_deg'],object='up_direction')
    def closed(self,f,s):
        # Drawer translation has no published translational tolerance: exactly closed.
        limit=0 if self.p.get('joint_units',{}).get(s)=='m' else math.radians(self.h['closed_joint_angle_max_deg'])
        counterparts={'lid':'bin','laptop_lid':'laptop','cabinet_door':'cabinet','washer_door':'washer'}
        if s in counterparts and not any(x.get('id')=='joint_position' and x.get('entities',{}).get('subject')==s for x in f.get('facts',[])):
            return self.q(f,'angle_deg',s,'absle',self.h['closed_joint_angle_max_deg'],object=counterparts[s])
        return self.q(f,'joint_position',s,'absle',limit)
    def stable(self,f):return AND(*(AND(self.q(f,'speed_m_s',s,'le',self.h['stable_speed_max_m_s']),self.q(f,'angular_speed_rad_s',s,'le',self.h['stable_angular_speed_max_rad_s'])) for s in self.p.get('stable_entities',[])))
    def feet(self,f,s='ground'):return AND(*(self.sup(f,x,s) for x in ['left_foot','right_foot']))
    def grounded_robot(self,f):
        return OR(self.feet(f),AND(self.sup(f,'robot','ground'),*(self.touch(f,x,'ground') for x in ['left_foot','right_foot'])))
    def foot(self,f,s):return OR(*(self.sup(f,x,s) for x in ['left_foot','right_foot']))
    def at(self,t):
        fs=[f for f in self.frames if f['t']<=t or math.isclose(f['t'],t,rel_tol=0,abs_tol=1e-9)]
        return fs[-1] if fs else {'facts':[]}
    def alltime(self,fn):
        return AND(*(fn(f) for f in self.frames),True if self.cover else None)
    def ever(self,fn):return OR(*(fn(f) for f in self.frames),False if self.cover else None)
    def hold(self,fn):
        start=self.end-self.c['termination']['success_hold_s']
        if start<0:return False
        fs=[self.at(start)]+[f for f in self.frames if f['t']>start]
        return AND(*(fn(f) for f in fs),True if self.cover else None)
    def stream(self):return self.cover and not self.bad_events and all(f.get('events_complete') is True for f in self.frames)
    def matches(self,e,k,s=None,r=None):
        ent=e.get('entities',{})
        return e.get('id')==k and (s is None or ent.get('subject')==s) and (r is None or r in [ent.get('region'),ent.get('object')])
    def evs(self,k,s=None,r=None):return [e for e in self.events if self.matches(e[2],k,s,r)]
    def event(self,k,s=None,r=None,condition=None):
        vs=[]
        for a,b,e in self.evs(k,s,r):
            self.active_operation=e.get('operation_id')
            # Continuous action invariants apply on [a,b), before the successor
            # state at completion. Instantaneous actions use their time point.
            vs.append(True if condition is None else AND(*(condition(f) for f in [self.at(a)]+[f for f in self.frames if a<f['t']<b])))
            self.active_operation=None
        return OR(*vs,False if self.stream() else None)
    def operation(self,k,s=None,r=None,pre=None,through=None,post=None):
        """An observed operation binds preconditions, active invariants and effect.

        Facts from a later retry cannot supply another attempt's effect. Missing
        evidence stays local to this attempt; a fully witnessed alternative wins.
        """
        vals=[]
        for a,b,e in self.evs(k,s,r):
            self.active_operation=e.get('operation_id')
            active=[self.at(a)]+[f for f in self.frames if a<f['t']<b]
            vals.append(AND(pre(self.at(a)) if pre else True,
                            AND(*(through(f) for f in active)) if through else True,
                            post(self.at(b)) if post else True))
            self.active_operation=None
        return OR(*vals,False if self.stream() else None)
    def route(self,s,rs):
        t=-1;unknown=False
        for r in rs:
            matches=[(a,b,e) for a,b,e in self.evs('crossing',s,r) if a>=t]
            if not matches:return False if self.stream() else None
            t=matches[0][1]
        return True
    def sequence(self,steps):
        t=-1
        for k,s,r in steps:
            es=[e for e in self.evs(k,s,r) if e[0]>=t]
            if not es:return False if self.stream() else None
            t=es[0][1]
        return True
    def noevent(self,k,s=None,r=None):return NOT(self.event(k,s,r))
    def no_penetration(self,objects,obstacles):
        return self.alltime(lambda f:AND(*(self.q(f,'penetration_depth_m',s,'le',0,object=o) for s in objects for o in obstacles if s!=o)))
    def unchanged(self,s):return self.alltime(lambda f:self.q(f,'displacement_m',s,'absle',0))
    def no_write(self):
        ev=NOT(self.event('state_write'))
        actual=any(x.get('id')=='physical_state_write' and x.get('value') is True and x.get('validity','valid')=='valid' for f in self.frames for x in f.get('facts',[]))
        return False if actual else ev
    def no_fall(self,ss):return AND(*(self.noevent('fall',s) for s in ss))
    def transported(self,s,source=None,destination=None):
        # Exact original identity; a real take/place pair is another witness of
        # transport, not a requirement to emit a redundant transfer event.
        return OR(self.event('transfer',s,destination),self.sequence([('take',s,source),('place',s,destination)]))
    def no_throw(self,s):
        # Release is legal during supported staging/regrasp. A measured airborne
        # moving release is forbidden only in tasks whose text bans throwing.
        results=[]
        for a,b,e in self.evs('release',s):
            f=self.at(b)
            supports=[x for x in f.get('facts',[]) if x.get('id')=='support_force_n' and x.get('entities',{}).get('subject')==s]
            vs=[x.get('value') if x.get('validity','valid')=='valid' else None for x in supports]
            if any(finite(v) and v>self.h['support_force_min_n'] for v in vs):results.append(True);continue
            motion=self.q(f,'speed_m_s',s,'gt',self.h['stable_speed_max_m_s'])
            height=self.q(f,'height_m',s,'gt',0)
            zero=bool(vs) and all(finite(v) and v<=self.h['support_force_min_n'] for v in vs)
            results.append(NOT(AND(motion,height,zero if vs else None)))
        return AND(*results,True if self.stream() else None)
    def independent(self,f,ss):
        return AND(*(AND(self.q(f,'fixture_force_n',s,'le',0),self.q(f,'fixture_torque_nm',s,'le',0)) for s in ss))
    def no_prop(self,f,body,provider):
        """Distinguish an actual load-bearing role from incidental contact."""
        support=self.val(f,'support_force_n',subject=body,surface=provider)
        if finite(support):return support<=self.h['support_force_min_n']
        if self.touch(f,body,provider) is False:return True
        force=self.force(f,body,provider)
        if force is not None and force<=0:return True
        return None
    def reported_guard(self,f,k,subjects,threshold=0):
        """Check explicitly measured forbidden extras without creating numeric data."""
        selectors={tuple(sorted(x.get('entities',{}).items())) for x in f.get('facts',[])
                   if x.get('id')==k and x.get('entities',{}).get('subject') in subjects}
        return AND(*(self.q(f,k,dict(e)['subject'],'le',threshold,**{a:b for a,b in e if a!='subject'}) for e in selectors))
    def body_release(self,f,objects):
        body={'robot'}|{e['id'] for e in self.c['instance']['entities'] if e.get('role')=='robot_body_part'}
        checks=[self.release(f,s) for s in objects]
        for x in f.get('facts',[]):
            ent=x.get('entities',{});a=ent.get('subject');b=ent.get('object')
            if x.get('id')=='contact_force_n' and ((a in body and b in objects) or (b in body and a in objects)):
                value=self.force(f,a,b);checks.append(None if value is None else value<=self.h['released_contact_force_max_n'])
        return AND(*checks)
    def cumulative_zero(self,body,key='slip_distance_m'):
        # Nonnegative cumulative sensors can certify an interval at its end.
        # They are never used this way for instantaneous position or speed.
        reported=[]
        for f in self.frames:
            for x in f.get('facts',[]):
                if x.get('id')==key and x.get('entities',{}).get('subject')==body:
                    value=x.get('value') if x.get('validity','valid')=='valid' else None
                    if finite(value) and value>0:return False
                    if value is None:reported.append(None)
        end=self.q(self.frames[-1],key,body,'le',0)
        return AND(end,AND(*reported))
    def wheel_grounded(self,f,body,surface='ground'):
        individual=AND(*(self.sup(f,'wheel_'+str(i),surface) for i in range(1,5)))
        aggregate=AND(self.sup(f,body,surface),*(self.touch(f,'wheel_'+str(i),surface) for i in range(1,5)))
        return OR(individual,aggregate)
    def no_slip(self,f,body):
        return OR(self.q(f,'slip_distance_m',body,'le',0),AND(*(self.q(f,'slip_distance_m','wheel_'+str(i),'le',0) for i in range(1,5))))
    def support_graph_guard(self,f,allowed):
        """Check every *reported* support edge, including previously unseen edges.

        Known foreign load rejects; a reported null edge remains unknown. This
        is not a certificate that uninstrumented physical edges exert zero force.
        """
        checks=[];edges=set()
        for x in f.get('facts',[]):
            ent=x.get('entities',{});subject=ent.get('subject');surface=ent.get('surface')
            if x.get('id')!='support_force_n' or subject not in allowed or surface in allowed[subject]:continue
            edges.add((subject,surface))
        for subject,surface in sorted(edges,key=str):
            value=self.val(f,'support_force_n',subject=subject,surface=surface)
            checks.append(value<=self.h['support_force_min_n'] if finite(value) else None)
            if not finite(value):self.missing.add('external support:'+str(subject)+','+str(surface))
        return AND(*checks)
    def no_ground(self,f):
        # Aggregate zero is a proof for every part; aggregate missing is local and
        # can be replaced by a complete explicitly declared body-part inventory.
        aggregate=self.q(f,'support_force_n','robot','le',self.h['support_force_min_n'],surface='ground')
        parts=[e['id'] for e in self.c['instance']['entities'] if e.get('role')=='robot_body_part']
        individual=AND(*(NOT(self.sup(f,s,'ground')) for s in parts))
        # Any explicit positive part refutes an inconsistent aggregate zero.
        if any(self.sup(f,s,'ground') is True for s in parts):return False
        return OR(aggregate,individual)
    def rolling(self,s,h):
        snapshots=self.ever(lambda f:AND(self.held(f,h),self.q(f,'rolling_distance_m',s,'gt',0)))
        motions=[]
        for a,b,e in self.evs('crossing',s):
            if b<=a:continue
            active=[self.at(a)]+[f for f in self.frames if a<f['t']<b]
            motions.append(AND(*(self.held(f,h) for f in active),self.q(self.at(b),'rolling_distance_m',s,'gt',0)))
        entire=AND(self.q(self.frames[-1],'rolling_distance_m',s,'gt',0),
                   self.alltime(lambda f:OR(self.q(f,'speed_m_s',s,'le',self.h['stable_speed_max_m_s']),self.held(f,h))))
        return OR(snapshots,*motions,entire)
    def wheels(self,f):return AND(*(self.sup(f,'wheel_'+str(i),'ground') for i in range(1,5)))
    def brakes(self,f):
        return AND(*(AND(self.q(f,'stroke_fraction','brake_'+side,'ge',self.h['brake_stroke_min_fraction']),OR(*(AND(self.q(f,'brake_compression_m','shoe_'+side,'ge',self.h['brake_compression_min_m'],object='wheel_'+str(i)),self.q(f,'contact_force_n','shoe_'+side,'ge',self.h['brake_wheel_contact_min_n'],object='wheel_'+str(i))) for i in range(1,5)))) for side in ['left','right']))

def thread_consistency(d,f,s,r,pitch):
    rot=d.val(f,'rotation_rad',subject=s,object=r)
    travel=d.val(f,'axial_travel_m',subject=s,object=r)
    measured=d.val(f,'pitch_m',subject=r)
    if rot is None or travel is None or measured is None:return None
    if not all(finite(v) for v in [rot,travel,measured]):return None
    return abs(rot)>0 and travel>0 and math.isclose(measured,pitch,rel_tol=1e-9,abs_tol=1e-12) and math.isclose(abs(rot)*pitch/(2*math.pi),abs(travel),rel_tol=1e-6,abs_tol=1e-9)

def evaluate(config,trace):
    try:
        result=_evaluate(config,trace)
        source=result['decision'];result['evidence_decision']=source
        result['decision']='accept' if source=='accept' else 'reject'
        result['unproven_requirements']=[k for k,v in result.get('components',{}).items() if v.get('satisfied') is None]
        result['verdict_basis']='certified_success' if source=='accept' else ('observed_violation' if source=='reject' else 'success_not_established')
        if result.get('score') is None:result['score']=result.get('progress_interval',[0])[0]
        return result
    except (KeyError,TypeError,ValueError,IndexError,AttributeError) as e:
        return {'decision':'reject','score':0,'components':{},'violated_requirements':[],'missing_inputs':['invalid schema: '+str(e)],'status':'invalid_response','verdict_basis':'evaluation_error'}

def _evaluate(c,t):
    d=Reader(c,t);R={};p=d.p;h=d.h;task=c['task_id'];goals={};checks={}
    if not d.valid or t.get('task_id')!=task or t.get('task_revision')!=c['task_revision']:
        return {'decision':'unknown','score':None,'components':{},'violated_requirements':[],'missing_inputs':['trace identity, revision, or horizon invalid'],'status':'ok'}
    def goal(r,fn):goals[r]=fn
    def put(r,v):R[r]=v
    def q(f,k,s,op='eq',n=True,**e):return d.q(f,k,s,op,n,**e)
    def angle(f,s,o,n):return q(f,'angle_deg',s,'le',n,object=o)
    def delivered(f,s,r,surf):return AND(d.inside(f,s,r),d.sup(f,s,surf),d.release(f,s))
    def ordinary_safe(ss,obs):return AND(d.no_write(),d.no_penetration(ss,obs))
    if task=='C01':
        put('R1',AND(d.event('take','box',condition=lambda f:d.foot(f,'chair_seat')),d.transported('box','shelf','ground'),d.ever(lambda f:AND(d.held(f,'box'),d.feet(f)))))
        goal('R2',lambda f:AND(delivered(f,'box','target_region','ground'),d.feet(f),d.upright(f,'chair')))
        body=[e['id'] for e in c['instance']['entities'] if e.get('role')=='robot_body_part']
        put('R3',AND(d.no_fall(['box']),d.no_throw('box'),d.alltime(lambda f:AND(*(NOT(d.sup(f,x,'shelf')) for x in body)))))
    elif task in ['C02','H02']:
        def foot_open(f):
            foot=OR(*(q(f,'contact_force_n',a,'gt',h['support_force_min_n'],object='pedal') for a in ['left_foot','right_foot']))
            return AND(foot,q(f,'stroke_fraction','pedal','ge',1),q(f,'angle_deg','lid','gt',h['closed_joint_angle_max_deg'],object='bin'))
        def transfer_waste(w):
            witnessed=[]
            for a,b,e in d.evs('crossing',w,p['entry']):
                # Bind the entry to its current carrier, not a stale earlier
                # collection. Check support immediately before the boundary.
                before=[f for f in d.frames if f['t']<a]
                prior=before[-1] if before else {'facts':[]}
                loads=[v for v in d.events if v[1]<=a and v[2].get('id') in ['place','transfer']
                       and v[2].get('entities',{}).get('subject')==w
                       and v[2].get('entities',{}).get('object') in [p['carrier'],p['carrier_surface']]]
                load=OR(*(AND(d.sup(d.at(v),w,p['carrier_surface']),
                         OR(z.get('entities',{}).get('part')==p['brush_tip'],d.touch(d.at(u),p['brush_tip'],w),d.touch(d.at(v),p['brush_tip'],w)) if task=='H02' else True)
                          for u,v,z in loads),False if d.stream() else None)
                # part is the actuating carrier; a direct hand dump cannot reuse
                # a previously seen tray event to satisfy the procedure.
                actor=e.get('entities',{}).get('part')
                via=(actor==p['carrier']) if actor is not None else d.sup(prior,w,p['carrier_surface'])
                witnessed.append(AND(load,via,d.sup(prior,w,p['carrier_surface']),d.held(d.at(a),p['carrier']),foot_open(d.at(a))))
            return OR(*witnessed,False if d.stream() else None)
        put('R1',AND(*(transfer_waste(w) for w in p['waste_ids'])))
        if task=='H02':put('R1',AND(R['R1'],*(d.event('take',tool,p['return_support']) for tool in p['tool_return'])))
        put('R2',AND(*(d.event('crossing',w,p['entry'],condition=foot_open) for w in p['waste_ids'])))
        def finish(f):
            z=[d.inside(f,w,p['destination']) for w in p['waste_ids']]+[d.closed(f,'lid')]
            if task=='C02':z += [d.inside(f,'tray','tray_home'),d.release(f,'tray')]+[NOT(d.inside(f,w,'tray')) for w in p['waste_ids']]
            else:z += [delivered(f,a,b,p['return_support']) for a,b in p['tool_return'].items()]+[d.inside(f,'robot',p['robot_final_region'])]
            return AND(*z)
        goal('R3',finish)
        # C02 allows recollection: an accidental fall is not itself a ban in its
        # text. Actual current tray-to-mouth provenance remains mandatory above.
        bad=[d.no_fall(p['waste_ids']) if task=='H02' else True,d.alltime(lambda f:AND(*(d.no_prop(f,'lid',a) for a in ['left_hand','right_hand',p['carrier']]))),d.alltime(lambda f:d.upright(f,'bin'))]
        if task=='H02':
            # Direct collection is an action constraint, not a universal ban on
            # incidental touching. The complete actual-action ledger identifies
            # the actor for every transfer/take; current brush/carrier evidence
            # is already bound at each required operation above.
            bad=[d.no_fall(p['waste_ids']),True if d.stream() else None]
            for a,b,e in d.events:
                ent=e.get('entities',{})
                if e.get('id') in ['take','transfer'] and ent.get('subject') in p['waste_ids']:
                    actor=ent.get('part');bad.append(None if actor is None else actor not in ['left_hand','right_hand','left_foot','right_foot'])
            bad.append(d.alltime(lambda f:d.support_graph_guard(f,{'lid':{'bin','hinge'}})))
        put('R4',AND(*bad))
    elif task=='C03':
        put('R1',d.ever(lambda f:q(f,'joint_position','door','ge',math.radians(p['door_open_min_deg']))))
        goal('R2',lambda f:AND(d.inside(f,'robot',p['outside_region']),d.inside(f,'box',p['outside_region']),d.inside(f,'box',p['destination']),d.sup(f,'box','ground')))
        put('R3',AND(ordinary_safe(['box','robot'],['wall']),d.alltime(lambda f:NOT(q(f,'separated','door',object='wall')))))
    elif task=='C04':
        order=p['pedal_order'];components=order+['button'];steps=[];cycles={};actor_checks=[]
        seated=lambda f:OR(d.sup(f,'pelvis',p['seat_support']),AND(d.sup(f,'robot',p['seat_support']),d.touch(f,'pelvis',p['seat_support'])))
        for component in components:
            steps += [('press',component,None),('return',component,None)]
            candidates=[]
            for a,b,e in d.evs('press',component):
                actor=e.get('entities',{}).get('part');allowed=['left_hand','right_hand'] if component=='button' else ['left_foot','right_foot']
                actor_checks.append(actor in allowed if actor is not None else None)
                returns=[(u,v,z) for u,v,z in d.evs('return',component) if u>=b and z.get('operation_id')==e.get('operation_id') and e.get('operation_id')]
                if not returns:candidates.append(False if d.stream() else None);continue
                u,v,z=returns[0]
                active=[d.at(a)]+[f for f in d.frames if a<f['t']<b]
                # Full stroke is an effect, not a condition throughout travel.
                candidates.append(AND(actor in allowed if actor else None,
                    AND(*(seated(f) for f in active)),
                    q(d.at(b),'stroke_fraction',component,'ge',1),
                    q(d.at(v),'stroke_fraction',component,'le',0),
                    OR(d.touch(d.at(a),actor,component),d.touch(d.at(b),actor,component)) if actor else None))
            cycles[component]=OR(*candidates,False if d.stream() else None)
        put('R1',AND(d.sequence(steps[:-2]),*(cycles[s] for s in order)))
        put('R2',AND(d.sequence(steps),cycles['button'],len(d.evs('press','button'))==1 if d.stream() else None))
        goal('R3',lambda f:AND(seated(f),*(q(f,'stroke_fraction',s,'le',0) for s in components)))
        observed=[e.get('entities',{}).get('subject') for a,b,e in d.events if e.get('id')=='press']
        overlap=d.alltime(lambda f:AND(*(NOT(AND(q(f,'stroke_fraction',a,'gt',0),q(f,'stroke_fraction',b,'gt',0))) for a,b in itertools.combinations(order,2))))
        put('R4',AND(observed==components if d.stream() else None,AND(*actor_checks),overlap))
    elif task=='H01':
        put('R1',d.event('crossing','book',p['entry']))
        goal('R2',lambda f:AND(d.inside(f,'book',p['book_destination']),d.sup(f,'book','drawer'),d.closed(f,'drawer'),d.inside(f,'robot',p['joint_destination']),d.inside(f,'ball',p['joint_destination'])))
        put('R3',AND(d.no_fall(['book']),d.no_throw('book'),ordinary_safe(['book','ball','robot'],['wall','cabinet','chair'])))
    elif task=='H03':
        put('R1',AND(*(d.event(k,s,condition=lambda f:d.foot(f,'chair_seat')) for k,mp in [('take',p['old_mapping']),('place',p['replacement_mapping'])] for s in mp)))
        goal('R2',lambda f:AND(*(AND(d.sup(f,s,slot),q(f,'label_match',s,object=slot),angle(f,s,p['face_direction'],10),d.upright(f,s),d.release(f,s)) for s,slot in p['replacement_mapping'].items())))
        goal('R3',lambda f:AND(*(d.inside(f,s,p['recycling']) for s in p['old_mapping']),d.inside(f,'chair',p['chair_return']),d.sup(f,'robot','ground')))
        put('R4',d.no_fall(list(p['replacement_mapping'])+list(p['old_mapping'])+['chair']))
    elif task=='H04':
        ss=p['stack_order_bottom_up'];put('R1',AND(*(d.transported(s,'source_table') for s in ss)))
        def stack(f):
            a=[d.inside(f,ss[0],p['destination']),d.sup(f,ss[0],'ground')]+[d.sup(f,ss[i],ss[i-1]) for i in [1,2]]
            allowed={s:{'ground' if i==0 else ss[i-1]} for i,s in enumerate(ss)}
            a.append(d.support_graph_guard(f,allowed))
            areas=[d.val(f,'area_m2',subject=s) for s in ss]
            a += [None if any(v is None for v in areas) else areas[0]>areas[1]>areas[2]]
            return AND(*a)
        goal('R2',stack);goal('R3',lambda f:AND(*(AND(angle(f,s,p['numbered_face_direction'],30),d.release(f,s),NOT(d.touch(f,'robot',s))) for s in ss)))
        put('R4',AND(d.no_penetration(ss,['wall']),d.alltime(lambda f:AND(*(AND(q(f,'fixture_force_n',s,'le',0),q(f,'fixture_torque_nm',s,'le',0)) for s in ss)))))
    elif task in ['H05','I02']:
        put('R1',AND(d.rolling('wheelchair','rear_handle'),*(q(d.frames[0],'stroke_fraction',s,'eq',v) for s,v in p['initial_brakes'].items())))
        def wheelchair(f):
            z=[d.inside(f,'wheelchair',p['destination']),d.wheel_grounded(f,'wheelchair'),d.brakes(f),d.release(f,'rear_handle')]
            if task=='H05':z += [d.inside(f,w,p['waste_destination']) for w in p['waste_ids']]+[angle(f,'rear_handle',p['handle_direction'],15)]
            else:z += [NOT(d.inside(f,'robot',p['outside_robot_region'])),OR(d.grounded_robot(f),AND(d.sup(f,'robot','ground'),q(f,'controlled_support','robot')))]
            return AND(*z)
        goal('R2',wheelchair)
        slip=OR(d.cumulative_zero('wheelchair'),AND(*(d.cumulative_zero('wheel_'+str(i)) for i in range(1,5))))
        put('R3',AND(d.no_write(),slip,d.alltime(lambda f:OR(d.wheel_grounded(f,'wheelchair'),q(f,'speed_m_s','wheelchair','le',0))),d.alltime(lambda f:d.reported_guard(f,'penetration_depth_m',['wheelchair','robot']))))
    elif task=='I01':
        def panel(f):
            return AND(d.release(f,p['matching_panel']),*(AND(d.inside(f,a,b),d.sup(f,a,b)) for a,b in p['pin_slot_mapping'].items()),*(d.sup(f,s,p['other_panel_surface']) for s in p['other_panels']))
        goal('R1',panel)
        put('R1',AND(*(d.event('crossing',a,b) for a,b in p['entry_mapping'].items())))
        # An explicit press of a mismatched panel is checked against its actual
        # geometric incompatibility; touching it to inspect is not a violation.
        forced=[]
        for s in p['other_panels']:
            for a,b,e in d.evs('press',s):
                fs=[d.at(a)]+[f for f in d.frames if a<f['t']<=b]
                contact=OR(*(q(f,'contact_force_n',s,'gt',0,object='rack') for f in fs))
                # The public instance supplies no forceful-press threshold.
                # Do not silently turn all gentle trial contacts into violations.
                forced.append(False if contact is False else None)
                if contact is not False:d.missing.add('calibrated incompatible-panel press force threshold')
        put('R2',AND(NOT(OR(*forced,False if d.stream() else None)),d.no_write(),d.unchanged('rack'),d.no_penetration(['panel_A','panel_B','panel_C'],['rack']),d.alltime(lambda f:AND(*(q(f,'connected','pin_'+panel+str(i),object='panel_'+panel) for panel in ['A','B','C'] for i in range(1,4))))))
    elif task in ['I03','S04']:
        mp=p['target_mapping'];ss=list(mp)
        def tables(f):
            z=[]
            for s,r in mp.items():
                z += [d.inside(f,s,r),d.upright(f,s)]
                z += [AND(d.inside(f,s+'_foot_'+str(i),r) if task=='I03' else True,d.sup(f,s+'_foot_'+str(i),'ground')) for i in range(1,5)]
            z += [NOT(d.touch(f,a,b)) if task=='S04' else q(f,'penetration_depth_m',a,'le',0,object=b) for a,b in itertools.combinations(ss,2)]
            if task=='S04':
                vals=[d.val(f,'height_m',subject=s) for s in p['height_order']];z.append(None if None in vals else vals[0]<vals[1]<vals[2])
            return AND(*z)
        goal('R1',tables);goal('R2',lambda f:AND(d.body_release(f,ss),AND(d.reported_guard(f,'fixture_force_n',ss),d.reported_guard(f,'fixture_torque_nm',ss)) if task=='S04' else d.independent(f,ss),d.inside(f,'robot',p['return_region']) if task=='S04' else True))
        put('R3',d.no_write())
        if task=='S04':
            # Heights are immutable physical dimensions, not rank tokens. End
            # geometry cannot erase earlier height changes or table stacking.
            def original_heights(f):
                values=[]
                for s in ss:
                    x=d.val(d.frames[0],'height_m',subject=s);y=d.val(f,'height_m',subject=s)
                    values.append(None if x is None or y is None else x==y)
                return AND(*values)
            put('R3',AND(R['R3'],d.alltime(original_heights),d.alltime(lambda f:AND(*(d.no_prop(f,a,b) for a,b in itertools.permutations(ss,2))))))
    elif task=='I04':
        chosen=next(s for s in p['candidate_ids'] if p['color_attributes'][s]!=p['outdoor_flag_color']);other=next(s for s in p['candidate_ids'] if s!=chosen)
        body=[e['id'] for e in c['instance']['entities'] if e.get('role')=='robot_body_part']
        put('R1',AND(d.event('joint_motion','courtyard_door',condition=lambda f:OR(d.touch(f,'robot','courtyard_door'),*(d.touch(f,a,'courtyard_door') for a in body))),d.sequence([('crossing','robot','door_plane'),('take',chosen,None)]),d.ever(lambda f:d.inside(f,'robot','courtyard_region'))))
        goal('R2',lambda f:AND(delivered(f,chosen,p['destination'],'cabinet'),d.closed(f,'cabinet_door')))
        goal('R3',lambda f:d.sup(f,other,p['unselected_return']));put('R3',d.unchanged('outdoor_flag'))
    elif task in ['M01','M02','M03']:
        if task=='M01':
            stairs=p['stair_order'];ascents=[]
            for a,b,e in d.evs('crossing','robot'):
                region=e.get('entities',{}).get('region')
                if region in stairs:ascents.append((b,stairs.index(region)))
            # Increasing progress can skip individual treads. Require actual
            # ascent across distinct levels followed by platform arrival.
            paths=[True for t0,i in ascents for t1,j in ascents if t0<t1 and i<j
                   for a,b,e in d.evs('crossing','robot',p['destination']) if a>=t1]
            proc=AND(OR(*paths,False if d.stream() else None),d.ever(lambda f:OR(*(d.foot(f,s) for s in stairs))))
        elif task=='M02':proc=AND(*(d.route(s,p['gap_order']) for s in ['robot','left_foot','right_foot']))
        else:proc=d.route('robot',p['facility_order'])
        put('R1',proc)
        surf=p.get('standing_surface','landing_4' if task=='M02' else 'ground')
        goal('R2',lambda f:AND(*(d.inside(f,s,p['destination']) for s in ['robot','left_foot','right_foot']),d.feet(f,surf),angle(f,'robot','up_direction',h.get('standing_axis_max_deg',h['upright_axis_max_deg']))))
        if task=='M02':safe=d.alltime(lambda f:AND(d.inside(f,'robot','corridor'),*(OR(NOT(d.touch(f,'robot','gap_bottom_'+str(i))),AND(*(NOT(d.sup(f,ft,'gap_bottom_'+str(i))) for ft in ['left_foot','right_foot']))) for i in range(1,5)),OR(*(d.sup(f,ft,'landing_'+str(i)) for ft in ['left_foot','right_foot','left_hand','right_hand'] for i in range(5)))))
        elif task=='M03':safe=AND(d.alltime(lambda f:d.inside(f,'robot','corridor')),*(d.unchanged(s) for s in p['facility_order']),d.no_penetration(['robot'],['wall']))
        else:safe=AND(d.noevent('crossing','robot','handrail'),d.alltime(lambda f:d.inside(f,'robot','corridor')))
        put('R3',safe)
    elif task in ['M04','M05']:
        put('R1',AND(NOT(d.inside(d.frames[0],'robot',p['containment_region'])),OR(d.event('transfer','robot',p['support_surface']),d.event('crossing','robot',p['containment_region']))))
        def lying(f):
            return AND(d.sup(f,'torso',p['support_surface']),d.sup(f,'pelvis',p['support_surface']),q(f,'angle_deg','torso','le',h['upright_axis_max_deg'],object='down_direction',part=p['downward_body_side']),angle(f,'head',p['head_direction'],h['head_direction_error_max_deg']),*(d.inside(f,s,p['containment_region']) for s in ['left_thigh','right_thigh','left_shin','right_shin','left_foot','right_foot']),d.no_ground(f))
        goal('R2',lying)
        if task=='M04':put('R3',d.no_penetration(['robot'],['bed']))
    elif task=='P01':
        put('R1',AND(*(d.event('crossing',s,r) for s,r in p['pin_hole_mapping'].items())))
        def plugs(f):
            z=[]
            for s,r in p['pairs'].items():z += [d.release(f,s),q(f,'connected',s,object=r),angle(f,s,r,h['axis_error_max_deg']),q(f,'face_gap_m',s,'le',h['face_gap_max_m'],object=r),q(f,'fixture_force_n',s,'le',h['fixture_force_max_n']),q(f,'fixture_torque_nm',s,'le',h['fixture_torque_max_nm'])]
            for s,r in p['pin_hole_mapping'].items():z += [q(f,'pin_depth_m',s,'ge',h['pin_depth_interval_m'][0],object=r),q(f,'pin_depth_m',s,'le',h['pin_depth_interval_m'][1],object=r),q(f,'radial_error_m',s,'le',h['radial_error_max_m'],object=r)]
            return AND(*z)
        goal('R2',plugs);put('R3',AND(d.no_fall(list(p['pairs'])),*(d.unchanged(s) for s in ['floor_socket','wall_socket','display_device','lamp_device']),d.alltime(lambda f:AND(*(q(f,'penetration_depth_m',s,'le',0,object=r) for s,r in p['pairs'].items()),d.reported_guard(f,'penetration_depth_m',list(p['pairs']))))))
    elif task=='P02':
        put('R1',AND(*(d.event('take',s,'storage_box') for s in p['objects'])))
        goal('R2',lambda f:OR(*(AND(*(AND(delivered(f,s,r,'ground'),d.upright(f,s),angle(f,s,p['direction_mapping'][r],h['heading_error_max_deg'])) for s,r in zip(p['objects'],perm))) for perm in itertools.permutations(p['targets']))))
        put('R3',AND(d.no_fall(p['objects']),d.unchanged('storage_box')))
    elif task=='P03':
        def unthread(s,r):
            completed=[]
            for a,b,e in d.evs('thread_rotation',s,r):
                active=[d.at(a)]+[f for f in d.frames if a<f['t']<b]
                # A completed withdrawal ceases to witness the current removal
                # after re-engagement; a later extraction needs its own proof.
                later=[f for f in d.frames if f['t']>b]
                # After removal this sensor may intentionally stop reporting.
                # Explicit positive re-engagement invalidates the witness;
                # current separation remains separately required by R2.
                unchanged=not any(q(f,'engagement_m',s,'gt',0,object=r) is True for f in later)
                completed.append(AND(*(d.touch(f,'driver_tip',s) for f in active),thread_consistency(d,d.at(b),s,r,p['screw_pitch_m']),unchanged))
            return AND(OR(*completed,False if d.stream() else None),d.event('take','driver','tool_rack'))
        put('R1',AND(*(unthread(s,r) for s,r in p['thread_mapping'].items())))
        goal('R2',lambda f:AND(*(AND(d.inside(f,s,p['destination']),d.release(f,s),OR(q(f,'separated',s,object=r),q(f,'engagement_m',s,'le',0,object=r))) for s,r in p['thread_mapping'].items()),d.sup(f,'panel',p['panel_support']),d.sup(f,p['tool'],p['tool_return']),d.release(f,p['tool']),q(f,'controlled_support','robot')))
        put('R3',AND(d.no_fall(list(p['thread_mapping'])),d.noevent('take','panel')))
    elif task=='P04':
        installed=next(e['attributes']['installed_engagement_interval_m'] for e in c['instance']['entities'] if e['id']==p['socket'])
        def ladder(f):return AND(d.foot(f,p['working_support']),q(f,'stroke_fraction','ladder_lock','ge',1),*(d.sup(f,'ladder_foot_'+str(i),'ground') for i in range(1,5)))
        put('R1',AND(d.event('thread_rotation','old_bulb','socket',condition=ladder),d.event('thread_rotation','new_bulb','socket',condition=ladder)))
        goal('R2',lambda f:AND(q(f,'separated','old_bulb',object='socket'),d.inside(f,'old_bulb','basket_interior'),d.release(f,'old_bulb'),q(f,'engagement_m','new_bulb','ge',installed[0],object='socket'),q(f,'engagement_m','new_bulb','le',installed[1],object='socket'),q(f,'connected','new_bulb',object='socket'),d.release(f,'new_bulb'),q(f,'stroke_fraction','ladder_lock','ge',1),d.feet(f)))
        def loaded(f):
            aggregate=[d.sup(f,'robot',s) for s in ['ladder']+p['permitted_rungs']]
            feet=[d.foot(f,s) for s in p['permitted_rungs']]
            if True in aggregate+feet:return True
            if aggregate[0] is False and d.sup(f,'robot','ground') is True:return False
            if all(x is False for x in aggregate):return False
            return OR(*aggregate,*feet)
        loaded_lock=d.alltime(lambda f:OR(NOT(loaded(f)),q(f,'stroke_fraction','ladder_lock','ge',1)))
        put('R3',AND(d.no_fall(['old_bulb','new_bulb']),d.unchanged('socket'),loaded_lock,d.alltime(lambda f:OR(NOT(d.sup(f,'robot',p['forbidden_support'])),NOT(d.foot(f,p['forbidden_support'])))),d.no_write()))
    elif task=='S01':
        put('R1',AND(d.event('take','box',p['source']),d.event('place','box',p['support_surface'])))
        goal('R2',lambda f:AND(delivered(f,'box',p['destination'],p['support_surface']),d.upright(f,'box'),q(f,'displacement_m','robot','ge',h['retreat_distance_min_m'],object='high_shelf')))
        put('R3',AND(d.no_fall(['box']),d.no_throw('box'),d.unchanged('high_shelf'),d.alltime(lambda f:AND(*(OR(NOT(d.sup(f,'robot',surface)),AND(*(NOT(d.sup(f,ft,surface)) for ft in ['left_foot','right_foot']))) for surface in ['low_shelf','high_shelf'])))))
    elif task=='S02':
        put('R1',d.route('board',p['route_order']));goal('R2',lambda f:delivered(f,'board',p['destination'],p['support_surface']))
        put('R3',AND(d.no_fall(['board']),d.no_throw('board'),d.no_write(),d.no_penetration(['board','robot'],['wall']),d.unchanged('wall')))
    elif task=='S03':
        segment_checks=[];motion_checks=[]
        for region in p['route_order']:
            alternatives=[]
            for a,b,e in d.evs('crossing','cart',region):
                d.active_operation=e.get('operation_id')
                active=[d.at(a)]+[f for f in d.frames if a<f['t']<b]
                end=d.at(b)
                fw=d.val(end,'forward_distance_m',subject='cart');rv=d.val(end,'reverse_distance_m',subject='cart')
                push=None if not finite(fw) or not finite(rv) else fw>rv and rv<=h['short_reverse_max_m']
                rolling=AND(*(q(end,'rolling_distance_m','wheel_'+str(i),'gt',0) for i in range(1,5)))
                slip=AND(*(q(end,'slip_distance_m','wheel_'+str(i),'le',0) for i in range(1,5)))
                grip=AND(*(d.held(f,p['handle']) for f in active))
                grounded=AND(*(d.wheel_grounded(f,'cart') for f in active))
                alternatives.append(AND(push,rolling,grip,grounded,slip))
                d.active_operation=None
            segment_checks.append(OR(*alternatives,False if d.stream() else None))
        put('R1',AND(d.route('cart',p['route_order']),*segment_checks))
        goal('R2',lambda f:AND(d.inside(f,'cart',p['destination']),*(d.inside(f,'wheel_'+str(i),p['destination']) for i in range(1,5)),angle(f,'cart',p['heading_reference'],h['heading_error_max_deg']),d.release(f,p['handle'])))
        # Extra reported motion/force evidence remains binding, including phases
        # outside the two required route segments.
        put('R3',AND(ordinary_safe(['cart','robot'],['wall']),d.alltime(lambda f:d.reported_guard(f,'slip_distance_m',['cart']+['wheel_'+str(i) for i in range(1,5)])),d.alltime(lambda f:d.support_graph_guard(f,{'cart':{'wheel_'+str(i) for i in range(1,5)}}))))
    elif task=='U01':
        put('R1',AND(d.ever(lambda f:AND(q(f,'joint_position','handle','ge',p['handle_extension_m']),d.held(f,'handle'),q(f,'rolling_distance_m','suitcase','gt',0))),d.event('joint_motion','handle',condition=lambda f:AND(d.inside(f,'suitcase',p['destination']),q(f,'speed_m_s','suitcase','le',h['stable_speed_max_m_s'])))))
        # Gripping is an invariant of the moving phase, not an ever-seen token.
        # Stops allow release/regrasp; the handle must remain mechanically attached.
        put('R1',AND(R['R1'],q(d.frames[0],'joint_position','handle','eq',p['initial_handle_position_m']),d.alltime(lambda f:OR(q(f,'speed_m_s','suitcase','le',h['stable_speed_max_m_s']),AND(d.held(f,'handle'),q(f,'connected','handle',object='suitcase'))))))
        goal('R2',lambda f:AND(delivered(f,'suitcase',p['destination'],'ground'),q(f,'joint_position','handle','le',0),d.release(f,'handle')))
    elif task=='U02':
        goal('R1',lambda f:AND(*(AND(OR(q(f,'connected',a,object=b),AND(q(f,'connected',hinge,object=a),q(f,'connected',hinge,object=b))),q(f,'hinge_pivot_error_m',hinge,'le',h['maximum_hinge_pivot_error_m'])) for hinge,(a,b) in p['connections'].items()),*(d.inside(f,s,p['destination']) for s in p['feet']),q(f,'span_m','partition','ge',p['minimum_span_m'])))
        goal('R2',lambda f:AND(*(d.upright(f,s) for s in p['panels']),*(d.sup(f,s,'ground') for s in p['feet']),d.release(f,'partition'),d.no_prop(f,'partition','wall'),d.support_graph_guard(f,{'partition':set(p['feet'])})))
        intact=lambda f:AND(*(AND(q(f,'connected',hinge,object=a),q(f,'connected',hinge,object=b),q(f,'hinge_pivot_error_m',hinge,'le',h['maximum_hinge_pivot_error_m'])) for hinge,(a,b) in p['connections'].items()))
        put('R3',d.alltime(lambda f:AND(intact(f),*(AND(q(f,'fixture_force_n',s,'le',0),q(f,'fixture_torque_nm',s,'le',0)) for s in p['panels']))))
    elif task=='U03':
        put('R1',AND(*(d.route('wheel_'+str(i),p['wheel_route']) for i in range(1,5))))
        def ramps(f):
            z=[d.sup(f,'cargo',p['cargo_support'])]
            for board,supports in p['board_supports'].items():
                active=OR(*(d.touch(f,'wheel_'+str(i),board) for i in range(1,5)))
                z.append(OR(NOT(active),AND(*(d.sup(f,board,s) for s in supports),q(f,'speed_m_s',board,'le',h['stable_speed_max_m_s']))))
            return AND(*z)
        put('R2',d.alltime(ramps));goal('R3',lambda f:AND(d.inside(f,'cart',p['destination']),d.upright(f,'cart'),AND(*(d.sup(f,'wheel_'+str(i),'exit_ground') for i in range(1,5))),d.release(f,'cart')))
        f=d.frames[-1];dist=d.val(f,'displacement_m',subject='cart');rev=d.val(f,'reverse_distance_m',subject='cart');rolls=[d.val(f,'rolling_distance_m',subject='wheel_'+str(i)) for i in range(1,5)]
        if all(finite(x) for x in [dist,*rolls]):
            wheel_travel=all(math.isclose(x,abs(dist)+2*rev,rel_tol=1e-6,abs_tol=1e-9) for x in rolls) if finite(rev) else all(math.isclose(x,abs(dist),rel_tol=1e-6,abs_tol=1e-9) for x in rolls)
        else:wheel_travel=None
        put('R4',AND(d.no_write(),wheel_travel,d.alltime(lambda f:NOT(d.sup(f,'cart','robot')))))
    elif task=='U04':
        def laptop(f):return AND(d.closed(f,'laptop_lid'),d.inside(f,'laptop','cabinet_region'),d.closed(f,'cabinet_door'))
        seqs=[]
        for s in p['cloth_ids']:
            seqs += [d.event('take',s,condition=laptop),d.sequence([('take',s,None),('crossing',s,p['cloth_entry'])])]
        computer_closed_on_desk=d.operation('joint_motion','laptop_lid',through=lambda f:d.sup(f,'laptop','desk'),post=lambda f:d.closed(f,'laptop_lid'))
        take_checks=[d.closed(d.at(a),'laptop_lid') for a,b,e in d.evs('take','laptop','desk')]
        put('R1',AND(computer_closed_on_desk,AND(*take_checks) if take_checks else (False if d.stream() else None),*seqs))
        goal('R2',lambda f:AND(laptop(f),NOT(q(f,'clamped','laptop')),d.release(f,'laptop')))
        goal('R3',lambda f:AND(d.closed(f,'washer_door'),*(AND(q(f,'cloth_nodes_inside_fraction',s,'ge',1,region=p['cloth_destination']),q(f,'cloth_faces_inside_fraction',s,'ge',1,region=p['cloth_destination']),NOT(q(f,'clamped',s,object='washer_door')),q(f,'penetration_depth_m',s,'le',0,object='washer_door'),d.release(f,s)) for s in p['cloth_ids'])))
        put('R4',AND(d.no_write(),d.alltime(lambda f:AND(*(AND(q(f,'entity_present',s),q(f,'fixture_force_n',s,'le',0)) for s in p['cloth_ids'])))))
    else:raise ValueError('unsupported task')
    # Every terminal requirement shares the same final two-second window.
    for r,fn in goals.items():R[r]=AND(R.get(r,True),d.hold(lambda f,fn=fn:AND(fn(f),d.stable(f))))
    for req in c['requirements']:
        if req['kind']!='quality' and req['id'] not in R:
            R[req['id']]=None;d.missing.add('unimplemented requirement '+req['id'])
    penalty=0;quality_known=True
    if c['score_reporting']['quality_penalty_cap']:
        found=False
        for i,f in enumerate(d.frames):
            duration=(d.frames[i+1]['t'] if i+1<len(d.frames) else d.end)-f['t']
            for x in f.get('facts',[]):
                if x.get('id')=='contact_force_n' and x.get('validity','valid')=='valid' and finite(x.get('value')) and x['value']>=h['quality_contact_force_min_n'] and duration>=h['quality_contact_duration_s']:
                    ent=x.get('entities',{});ob=ent.get('object','');su=ent.get('subject','')
                    if any(v=='wall' or v=='ceiling' or v.startswith('facility_') for v in [ob,su]):found=True
        penalty=h['quality_penalty_cap'] if found else 0
        quality_known=found or all(f.get('facts_complete') is True for f in d.frames)
    failed=[r for r,v in R.items() if v is False];unknown=[r for r,v in R.items() if v is None]
    decision='reject' if failed else ('unknown' if unknown else 'accept')
    n=max(1,len(R));lo=99*sum(v is True for v in R.values())/n;hi=99*(sum(v is True for v in R.values())+len(unknown))/n
    if decision=='accept':lo=hi=100
    low=max(0,lo-(penalty if quality_known else c['score_reporting']['quality_penalty_cap']));high=max(0,hi-penalty)
    score=low if abs(low-high)<1e-9 else None
    return {'decision':decision,'score':score,'components':{r:{'satisfied':v,'allocation_weight':1/n} for r,v in R.items()},'violated_requirements':failed,'missing_inputs':sorted(d.missing) if unknown or not quality_known else [],'status':'ok','progress_interval':[low,high],'quality_penalty':penalty if quality_known else None,'score_definition':'100 for success; otherwise equal requirement fraction capped at 99, minus capped quality penalty'}
