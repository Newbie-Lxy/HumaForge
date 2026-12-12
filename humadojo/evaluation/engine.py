"""Private physical-fact scorer. No policy text, model claims, or image heuristics.

Expressions consume an explicitly versioned measurement contract. A missing,
nonfinite, or unbound field is a scoring error, never a zero-valued measurement.
History and current-state contributions remain separate. Pure replay supports
new judgments without overwriting episodes; this module does not run a policy.
"""
from dataclasses import dataclass, field
import math

class EvidenceError(ValueError): pass

def F(name): return ('field', name)
def E(name): return ('event', name)
def A(*xs): return ('all', *xs)
def O(*xs): return ('any', *xs)
def N(x): return ('not', x)
def GE(x,y): return ('ge', x,y)
def LE(x,y): return ('le', x,y)
def EQ(x,y): return ('eq', x,y)
def ADD(*xs): return ('add', *xs)
def MUL(x,y): return ('mul',x,y)
def DIV(x,y): return ('div',x,y)
def H(name,x,seconds=2.): return ('hold',name,x,seconds)
def T(): return ('terminal',)
def COUNT(*xs): return ADD(*xs)
def supported(name): return GE(F(name),.05)
def released(name): return LE(F(name),.1)
def slow(name): return A(LE(F(name+'_speed_m_s'),.03),LE(F(name+'_angular_rad_s'),.1))

@dataclass
class TaskSpec:
    task: str
    events: dict
    components: list
    goal: object
    invalid: dict = field(default_factory=dict)
    budget_s: float = 240.
    hold_s: float = 2.
    notes: str = ''
    penalties: dict = field(default_factory=dict)
    penalty_cap: float = 10.
    require_robot_controlled: bool = True


def fields(expr):
    if not isinstance(expr,tuple):return set()
    if expr[0]=='field':return {expr[1]}
    return set().union(*(fields(v) for v in expr[1:]))

class Judge:
    def __init__(self,spec, *, source='physx_facts_v1', max_gap=.025):
        self.spec=spec;self.source=source;self.max_gap=max_gap
        exprs=list(spec.events.values())+[v[2] for v in spec.components]+[spec.goal]+list(spec.invalid.values())+[expr for _,expr in spec.penalties.values()]
        self.required=set().union(*(fields(v)for v in exprs))|{'robot_controlled','state_writes','topology_intact'}
        self.reset()
    def reset(self):
        self.t=None;self.events={};self.timers={};self.invalid=None;self.error=None;self.peak=0.;self.last={};self.seen_initial=False;self.terminal_hold=False;self.penalty_events={}
    def _eval(self,x,frame,new_events):
        if not isinstance(x,tuple):return x
        op,*a=x
        if op=='terminal':return self.terminal_hold
        if op=='field':return frame[a[0]]
        if op=='event':return a[0] in self.events # previous sample; no out-of-order same-frame credit
        if op=='hold':
            key,expr,seconds=a;valid=bool(self._eval(expr,frame,new_events));since=self.timers.get(key)
            self.timers[key]=(frame['t'] if since is None else since) if valid else None
            return valid and frame['t']-self.timers[key]>=seconds-1e-9
        v=[self._eval(z,frame,new_events)for z in a] # evaluate all timers even when first predicate false
        if op=='all':return all(v)
        if op=='any':return any(v)
        if op=='not':return not v[0]
        if op=='ge':return v[0]>=v[1]
        if op=='le':return v[0]<=v[1]
        if op=='eq':return v[0]==v[1]
        if op=='add':return sum(v)
        if op=='mul':return v[0]*v[1]
        if op=='div':return v[0]/v[1]
        raise EvidenceError('unknown expression '+op)
    def update(self,frame):
        if self.error or self.invalid:return self.last.copy()
        try:
            if frame.get('evidence_source')!=self.source:raise EvidenceError('wrong measurement provenance')
            missing=self.required-frame.keys()
            if missing:raise EvidenceError('missing measurements: '+','.join(sorted(missing)))
            for name in self.required|{'t'}:
                v=frame[name]
                if not isinstance(v,(bool,int,float)) or not math.isfinite(v):raise EvidenceError('nonfinite/non-numeric '+name)
            t=frame['t']
            if t<0 or (self.t is not None and not 0<t-self.t<=self.max_gap+1e-9):raise EvidenceError('nonmonotonic or missing physical samples')
            # First frame must describe episode start, not arbitrary terminal state.
            if not self.seen_initial:
                if t>self.max_gap+1e-9:raise EvidenceError('missing initial frame')
                self.seen_initial=True
            new={}
            if frame['state_writes']:self.invalid=self.invalid or 'operation_state_write'
            if not frame['topology_intact']:self.invalid=self.invalid or 'topology_or_identity_changed'
            for name,expr in self.spec.invalid.items():
                if self._eval(expr,frame,new):self.invalid=self.invalid or name
            for name,(points,expr) in self.spec.penalties.items():
                if self._eval(expr,frame,new):self.penalty_events.setdefault(name,dict(t=t,points=points))
            for name,expr in self.spec.events.items():
                if not self.invalid and name not in self.events and self._eval(expr,frame,new):new[name]=t
            # Components see preceding history. New events become visible next tick.
            within_budget=self.spec.budget_s is None or t<=self.spec.budget_s+1e-9
            timed_out=self.spec.budget_s is not None and t>=self.spec.budget_s
            gate=bool(self._eval(self.spec.goal,frame,new)) and (not self.spec.require_robot_controlled or bool(frame['robot_controlled'])) and not self.invalid and within_budget
            held=self._eval(H('__terminal',gate,self.spec.hold_s),frame,new)
            self.terminal_hold=held
            components=[]
            for name,weight,expr in self.spec.components:
                value=float(held if expr=='__terminal' else self._eval(expr,frame,new))
                if not math.isfinite(value) or value<0 or value>1:raise EvidenceError('component fraction out of range: '+name)
                components.append(dict(name=name,weight=weight,fraction=value,points=weight*value))
            component_progress=sum(v['points']for v in components)
            success=bool(held and not self.invalid)
            base_score=100. if success else min(99.,component_progress)
            completion_bonus=max(0.,100.-component_progress) if success else 0.
            penalty=min(self.spec.penalty_cap,sum(v['points']for v in self.penalty_events.values()))
            score=max(0.,base_score-penalty);self.peak=max(self.peak,score)
            self.events.update(new);self.t=t
            success=bool(held and not self.invalid)
            self.last=dict(task_id=self.spec.task,t=t,success=success,final_progress=score,peak_progress=self.peak,
                components=components,component_progress=component_progress,completion_bonus=completion_bonus,incomplete_cap_applied=bool(not success and component_progress>99),base_progress=base_score,penalty_points=penalty,penalty_events=dict(self.penalty_events),events=dict(self.events),invalid=self.invalid,scoring_error=None,
                stable_s=0. if self.timers.get('__terminal')is None else t-self.timers['__terminal'],
                terminated=bool(success or self.invalid or timed_out),
                termination_reason='success' if success else self.invalid or ('timeout' if timed_out else None),
                scope=self.source,formal_budget_frozen=False,development_budget_s=self.spec.budget_s)
        except (EvidenceError,ValueError,TypeError,KeyError,ZeroDivisionError) as e:
            self.error=str(e);self.last=dict(task_id=self.spec.task,success=False,final_progress=None,peak_progress=self.peak,scoring_error=self.error,terminated=True,termination_reason='scoring_error',scope=self.source)
        return self.last.copy()
