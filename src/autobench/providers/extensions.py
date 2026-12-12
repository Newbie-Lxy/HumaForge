"""Queryable future-provider contracts; never report unknown geometry as interactive."""
from dataclasses import dataclass,asdict
from typing import Protocol

@dataclass
class Candidate:
    id:str
    source:dict
    media:list
    scale_m:float|None
    geometry:dict|None
    unknown_fields:list
    checks:list
    interactive:bool=False

class Provider(Protocol):
    def describe_capabilities(self)->dict: ...
    def search(self,query:dict)->list[Candidate]: ...
    def produce(self,request:dict)->Candidate: ...
    def normalize(self,candidate:Candidate)->dict: ...
    def compile(self,candidate:Candidate,backend:str)->dict: ...

class FutureProvider:
    def __init__(self,name):
        if name not in {'sam3d','video_real2sim','new_robot','new_policy'}:raise ValueError(name)
        self.name=name
    def describe_capabilities(self):
        return {'provider':self.name,'status':'future_extension','implemented':False,
          'input_contract':{'media':'image/video references plus provenance','scale':'known metres or null'},
          'output_contract':'Candidate','required_followup':['scale calibration','articulation','mass/inertia','collision','semantic binding','physics validation'],
          'checks':'No check passes solely from a candidate mesh'}
    def search(self,query):return []
    def produce(self,request):
        raise NotImplementedError(f'{self.name}: provider is declared but not implemented; requirements preserved')
    def normalize(self,candidate):
        result=asdict(candidate);result['interactive']=False
        result['unknown_fields']=sorted(set(result['unknown_fields'])|{'articulation','mass','collision','scale'} if candidate.scale_m is None else set(result['unknown_fields'])|{'articulation','mass','collision'})
        return result
    def compile(self,candidate,backend):
        raise ValueError('Candidate needs physical completion and backend validation before compilation')
