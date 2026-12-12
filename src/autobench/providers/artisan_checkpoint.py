"""Safe original-harness recovery at a provider wait boundary, never mid-tool."""
from __future__ import annotations
import hashlib
import json
import math
from pathlib import Path
from autobench.jobs import atomic_json

_SKIP={"llm","codec","cost","trace","display","backend","policies","cassette","recorder","_policy"}

def _encode(v):
    if isinstance(v,Path): return {"$path":str(v)}
    if isinstance(v,set): return {"$set":[_encode(x) for x in v]}
    if isinstance(v,tuple): return {"$tuple":[_encode(x) for x in v]}
    if isinstance(v,list): return [_encode(x) for x in v]
    if isinstance(v,dict): return {str(k):_encode(x) for k,x in v.items()}
    # Native distance evidence uses infinity for an absent contact. Preserve
    # that value across recovery without writing non-standard JSON numbers.
    if isinstance(v,float) and not math.isfinite(v): return {"$float":str(v)}
    if v is None or isinstance(v,(str,bool,int,float)): return v
    raise TypeError(type(v).__name__)

def _decode(v):
    if isinstance(v,list): return [_decode(x) for x in v]
    if isinstance(v,dict):
        if set(v)=={"$float"} and v["$float"] in ("inf","-inf","nan"): return float(v["$float"])
        if set(v)=={"$path"}: return Path(v["$path"])
        if set(v)=={"$set"}: return set(_decode(x) for x in v["$set"])
        if set(v)=={"$tuple"}: return tuple(_decode(x) for x in v["$tuple"])
        return {k:_decode(x) for k,x in v.items()}
    return v

def _inputs(case):
    inputs={name:hashlib.sha256((case/name).read_bytes()).hexdigest() if (case/name).exists() else None
            for name in ("model.py","blueprint.json","tasks.json","qa_tests.py")}
    # Absence preserves historical checkpoint identity; new multimodal runs
    # additionally bind the immutable reference manifest and verified bytes.
    if (case/'prior_blueprint.json').exists():inputs['prior_blueprint.json']=hashlib.sha256((case/'prior_blueprint.json').read_bytes()).hexdigest()
    if (case/'reference_media.json').exists():
        from .artisan_media import case_references
        case_references(case)
        inputs['reference_media.json']=hashlib.sha256((case/'reference_media.json').read_bytes()).hexdigest()
    if (case/'validation_contract.json').exists():
        from .artisan_static import load_contract
        load_contract(case)
        inputs['validation_contract.json']=hashlib.sha256((case/'validation_contract.json').read_bytes()).hexdigest()
    return inputs

def attach(harness, checkpoint):
    checkpoint=Path(checkpoint)
    marker=checkpoint.with_suffix(".boundary.json")
    original_generate=harness._generate
    original_dispatch=harness._dispatch_tool

    async def generate(conversation, tools):
        state={}
        for key,value in harness.__dict__.items():
            if key in _SKIP or callable(value): continue
            try: state[key]=_encode(value)
            except TypeError: pass
        atomic_json(checkpoint,{"schema_version":1,"conversation":_encode(conversation),"state":state,
            "input_hashes":_inputs(harness.model_path.parent),"safe_boundary":"provider_wait",
            "remaining_turns":max(1,harness.max_turns-getattr(harness,"_turn",1)+1)})
        atomic_json(marker,{"state":"provider_wait"})
        return await original_generate(conversation,tools)

    def dispatch(name,args):
        atomic_json(marker,{"state":"tool_inflight","tool":name})
        result=original_dispatch(name,args)
        atomic_json(marker,{"state":"tool_completed","tool":name})
        return result

    harness._generate=generate
    harness._dispatch_tool=dispatch

def restore(harness, checkpoint):
    checkpoint=Path(checkpoint)
    marker=json.loads(checkpoint.with_suffix(".boundary.json").read_text())
    saved=json.loads(checkpoint.read_text())
    if marker["state"]!="provider_wait":
        raise RuntimeError("Not a safe provider-wait checkpoint; interrupted tool needs diagnosis before recovery")
    if saved["input_hashes"]!=_inputs(harness.model_path.parent):
        raise RuntimeError("Source or QA inputs changed after checkpoint; refuse stale continuation")
    for key,value in saved["state"].items():
        if key not in _SKIP: setattr(harness,key,_decode(value))
    harness.max_turns=saved["remaining_turns"]
    if hasattr(harness,'display'): harness.display.max_turns=harness.max_turns
    return _decode(saved["conversation"])


def blueprint_gate(case,state):
    """Stop once at the immutable blueprint, until its exact digest is acknowledged."""
    from pathlib import Path
    import hashlib,json,time
    from autobench.jobs import Conflict
    case=Path(case);source=case/'blueprint.json'
    if state.get('stages',{}).get('blueprint',{}).get('status')!='completed' or not source.is_file():
        raise Conflict('Blueprint checkpoint requires a completed native design')
    digest=hashlib.sha256(source.read_bytes()).hexdigest()
    checkpoint=state.get('blueprint_checkpoint')
    if checkpoint and checkpoint['sha256']!=digest:raise Conflict('Frozen review blueprint changed; create a new revision')
    if not checkpoint:
        checkpoint={'path':str(source),'sha256':digest,'created_at':time.time(),'scope':'Native design only; geometry and physics not yet generated or checked'}
        state['blueprint_checkpoint']=checkpoint
    ack=case.parent/'blueprint_acknowledgement.json'
    if ack.is_file():
        body=json.loads(ack.read_text())
        if body.get('sha256')!=digest:raise Conflict('Blueprint approval does not match reviewed version')
        state.pop('status',None);return True
    state['status']='awaiting_blueprint_review';return False
