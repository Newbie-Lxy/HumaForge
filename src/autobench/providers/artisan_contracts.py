"""Freeze explicitly selected native validation semantics for a new case."""
import hashlib
import inspect
import json
from pathlib import Path
import time
from autobench.jobs import atomic_json
from . import artisan_static

def validate_static_export(urdf_path):
    """Check actual exported topology, not only authored blueprint intent."""
    from xml.etree import ElementTree as ET
    root=ET.parse(urdf_path).getroot()
    links=root.findall('link');joints=root.findall('joint')
    if len(links)!=1 or joints:
        raise ValueError('static-rigid.v1 actual URDF must contain one body and zero internal joints')
    if not links[0].findall('collision') or links[0].find('inertial') is None:
        raise ValueError('static-rigid.v1 actual rigid body requires collision and inertia')
    return {'status':'pass','link_count':1,'internal_joint_count':0,
        'urdf_sha256':artisan_static.sha(urdf_path),
        'scope':'Actual rigid-body topology, collision presence and inertia presence; physical validity remains native P4'}

def initialize_static_contract(case,native_design_class):
    case=Path(case);state=json.loads((case/'artisan_run_state.json').read_text())
    selected=state.get('validation_contract_requested')
    if selected is None:return
    if selected!=artisan_static.VERSION:raise ValueError('Unsupported explicit validation contract')
    path=case/'validation_contract.json'
    if path.exists():artisan_static.load_contract(case);return
    if (case/'design_session.json').exists():raise RuntimeError('Cannot change validation semantics after native session begins; explicit migration required')
    contract={'version':selected,'created_at':time.time(),'request_sha256':state['request_sha256'],
        'selection':'Explicit field in frozen new-run request, before first native model call',
        'adapter_path':str(Path(artisan_static.__file__).resolve()),'adapter_sha256':artisan_static.sha(artisan_static.__file__),
        'native_writer_sha256':hashlib.sha256(inspect.getsource(native_design_class._write_blueprint).encode()).hexdigest(),
        'scope':'One rigid root body; unchanged applicable native geometry/QA/physics/render/review checks',
        'inapplicable':['mandatory moving joint','internal articulation rollout','open-pose review'],
        'robot_tasks':'Separate backend evidence required; no inferred pickup/place operation binding'}
    atomic_json(path,contract)
