"""Preserve source-bound author metadata without upgrading it to physical proof."""
import hashlib
import json
from pathlib import Path
from autobench.jobs import atomic_json,Conflict

def sha(path):return hashlib.sha256(Path(path).read_bytes()).hexdigest()

def export_authored_metadata(case,model_sha256):
    """Called only within the production finalizer's existing OS sandbox."""
    from sdk.runtime.runtime import load_object_model
    from sdk._core.v0.assets import activate_asset_session,asset_session_for_script
    from sdk import TestContext
    from pipeline.tools.probe_model.helpers import ProbeSession
    case=Path(case);model_path=case/'model.py'
    if sha(model_path)!=model_sha256:raise Conflict('Metadata model source differs from accepted candidate')
    with activate_asset_session(asset_session_for_script(model_path,preserve_existing_base=True)):
        model=load_object_model(model_path)
        metadata={'model':getattr(model,'meta',{}) or {},
            'parts':{p.name:getattr(p,'meta',{}) or {} for p in model.parts}}
        # JSON only: never stringify opaque executable objects into fake metadata.
        metadata=json.loads(json.dumps(metadata,allow_nan=False))
        bbox=ProbeSession(model,TestContext(model,asset_root=case)).overall_aabb()
    if sha(model_path)!=model_sha256:raise Conflict('Model source changed during metadata extraction')
    record={'schema_version':'authored-metadata.v1','model_sha256':model_sha256,
        'provenance':'Metadata authored in the exact generated model.py and extracted inside the native stage sandbox',
        'verification_scope':'Author declarations, not measured physical support/graspability or robot success. Geometry bounds are computed from visual geometry, not a collision/contact test.',
        'metadata':metadata,'visual_geometry_bounds_m':bbox,
        'visual_geometry_dimensions_m':([bbox['max'][i]-bbox['min'][i] for i in range(3)] if bbox else None)}
    path=case/'authored_metadata.json';atomic_json(path,record)
    return path

def import_authored_metadata(reference,model_sha256):
    path=Path(reference['path'])
    if sha(path)!=reference['sha256']:raise Conflict('Authored metadata bytes changed after acceptance')
    record=json.loads(path.read_text())
    if record.get('schema_version')!='authored-metadata.v1' or record.get('model_sha256')!=model_sha256:
        raise Conflict('Authored metadata is not bound to the accepted source')
    return record

def declared_support_surfaces(record):
    """Preserve heterogeneous author schemas and their exact metadata location."""
    result=[];seen=set();metadata=record.get('metadata',{})
    owners=[('model',metadata.get('model',{}),None)]
    owners.extend(('parts.'+name,value,name) for name,value in metadata.get('parts',{}).items())
    for location,fields,part in owners:
        if not isinstance(fields,dict):continue
        for key in ('support_surfaces','support_surface'):
            values=fields.get(key)
            if isinstance(values,dict):values=[values]
            if not isinstance(values,list):continue
            for index,value in enumerate(values):
                if not isinstance(value,dict):continue
                identity=json.dumps(value,sort_keys=True)
                if identity in seen:continue
                seen.add(identity)
                result.append({'metadata_path':f'{location}.{key}[{index}]','source_part':part,
                    'authored':value,'verification_scope':'Author declaration; physical support not established by this metadata'})
    return result
