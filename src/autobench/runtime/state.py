"""Private evaluator state normalization with explicit semantic binding metadata."""
from __future__ import annotations
from dataclasses import dataclass
import math

@dataclass(frozen=True)
class FieldBinding:
    semantic_id: str
    source_field: str
    units: str
    parent_frame: str
    source_entity: str


def normalize_samples(rows, bindings: list[FieldBinding], *, time_field: str,
                      max_gap_s: float, backend: str, time_offset_s=0.):
    """No name guesses, physics inference, or implicit array-index bindings.

Missing/nonfinite values fail rather than silently satisfying a predicate. Source
recording time offsets must be disclosed by the caller (some native recorders label
post-step state with the pre-step counter). These records never enter policy obs.
"""
    if len({b.semantic_id for b in bindings})!=len(bindings):raise ValueError('Duplicate semantic ID')
    if not 0<max_gap_s<math.inf:raise ValueError('Finite sampling interval required')
    if any(not all((b.semantic_id,b.source_field,b.units,b.parent_frame,b.source_entity)) for b in bindings):
        raise ValueError('Complete explicit binding required')
    output=[];previous=None
    def finite(value):
        if isinstance(value,(int,float)):return math.isfinite(value)
        if isinstance(value,(tuple,list)):return all(finite(x) for x in value)
        return False
    for index,row in enumerate(rows):
        t=row[time_field]+time_offset_s
        if not math.isfinite(t):raise ValueError('Nonfinite time')
        if previous is not None and (t<=previous or t-previous>max_gap_s+1e-9):raise ValueError('Missing/reordered sample')
        state={}
        for binding in bindings:
            value=row[binding.source_field]
            if not finite(value):raise ValueError('Invalid state '+binding.semantic_id)
            state[binding.semantic_id]={'value':value,'units':binding.units,'parent_frame':binding.parent_frame,'source_entity':binding.source_entity,'source_field':binding.source_field}
        output.append({'schema_version':1,'backend':backend,'sample_index':index,'time_s':t,'time_offset_s':time_offset_s,'state':state,'visibility':'evaluator_private'})
        previous=t
    return output


def public_observation(observation: dict, allowed=('rgb','proprioception','instruction')) -> dict:
    """Construct a new whitelist projection, rather than handing out GT and warning."""
    import copy
    return {key:copy.deepcopy(observation[key]) for key in allowed if key in observation}
