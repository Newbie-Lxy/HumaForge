"""Explicit, case-bound zero-articulation adapter; upstream files stay unchanged.

Only the articulated-only blueprint guards and the open-pose review requirement
are inapplicable. Collision, physical support, QA, render and review gates remain.
"""
from __future__ import annotations
import ast
import hashlib
import inspect
import json
import math
from pathlib import Path
import textwrap
import types

VERSION = 'static-rigid.v1'
GUIDANCE = '''
VALIDATION CONTRACT static-rigid.v1 (explicit new-project adapter): This case is
ONE rigid body, with zero internal joints or couplings. Editable dimensions are
parameters, never actuators. Do not add fake moving mechanisms to satisfy legacy
articulated-only wording. Structure, geometry, materials, collision, inertial
properties, fixed/free-root physical validation, true QA and image review remain
mandatory. Internal articulation/moving-joint tests and open/swept pose are N/A;
report this explicitly, never claim an articulation rollout passed. Review the
kinematics rubric as rigid assembly consistency and explain its restricted scope.
Support/grasp regions must match real geometry. A free transported body is NOT
an internal joint. Do not label pickup/place as push_whole_body: native v2
manipulation operations cannot represent those robot tasks. Preserve their intent
in blueprint/metadata and report robot execution pending; omit tasks.json when no
truthful native operation can be authored. No artificial motion evidence, fake
PASS, empty QA suite or implicit backend/robot success is permitted.
'''

def sha(path): return hashlib.sha256(Path(path).read_bytes()).hexdigest()

def validate_static(bp):
    if bp.get('joints') != [] or bp.get('couplings', []) != []:
        raise ValueError('static-rigid.v1 requires exactly zero joints and couplings')
    parts=bp.get('parts')
    if not isinstance(parts,list) or len(parts)!=1 or not isinstance(parts[0],dict):
        raise ValueError('static-rigid.v1 requires one rigid root part')
    if parts[0].get('parent') not in (None,'') or parts[0].get('motion_gate'):
        raise ValueError('static-rigid.v1 forbids parent articulation or motion gates')
    for label,dims in [('target',bp.get('target_dimensions')),('part',parts[0].get('dimensions'))]:
        if not isinstance(dims,dict) or any(isinstance(dims.get(k),bool) or not isinstance(dims.get(k),(int,float)) or not math.isfinite(dims[k]) or dims[k]<=0 for k in ('x','y','z')):
            raise ValueError(f'{label}: three positive finite dimensions required')

def load_contract(case):
    case=Path(case); path=case/'validation_contract.json'
    if not path.exists(): return None
    contract=json.loads(path.read_text())
    if contract.get('version')!=VERSION or contract.get('adapter_sha256')!=sha(__file__):
        raise RuntimeError('Static validation contract version/source changed; freeze an explicit new contract')
    state=json.loads((case/'artisan_run_state.json').read_text())
    if contract['request_sha256']!=state['request_sha256']:
        raise RuntimeError('Static validation contract request identity mismatch')
    return contract

def _adapted_writer(original):
    tree=ast.parse(textwrap.dedent(inspect.getsource(original)))
    fn=tree.body[0]; removed=[]
    for node in list(fn.body):
        if not isinstance(node,ast.If): continue
        strings=' '.join(n.value for n in ast.walk(node) if isinstance(n,ast.Constant) and isinstance(n.value,str))
        if ('an articulated object needs at least one' in strings or 'every joint is `fixed`' in strings):
            fn.body.remove(node);removed.append(strings)
    if len(removed)!=2: raise RuntimeError('Upstream blueprint guards changed; refuse implicit adaptation')
    namespace={}
    exec(compile(ast.fix_missing_locations(tree),'<static-rigid.v1 native blueprint adapter>','exec'),original.__globals__,namespace)
    return namespace[original.__name__]

def apply_design(harness,case):
    contract=load_contract(case)
    if contract is None:return False
    original=type(harness)._write_blueprint
    if hashlib.sha256(inspect.getsource(original).encode()).hexdigest()!=contract['native_writer_sha256']:
        raise RuntimeError('Original blueprint validator changed after contract freeze')
    adapted=_adapted_writer(original)
    def write(self,content):
        try:validate_static(json.loads(content))
        except (ValueError,TypeError,KeyError) as exc:return 'BLUEPRINT REJECTED (static-rigid.v1): '+str(exc)
        return adapted(self,content)
    harness._write_blueprint=types.MethodType(write,harness)
    harness.system_prompt+='\n'+GUIDANCE+'\nFrozen contract: '+json.dumps(contract,sort_keys=True)
    return True

def apply_harness(harness,case,*,review=False):
    contract=load_contract(case)
    if contract is None:return False
    validate_static(json.loads((Path(case)/'blueprint.json').read_text()))
    addition='\n'+GUIDANCE+'\nFrozen contract: '+json.dumps(contract,sort_keys=True)
    if addition not in harness.SYSTEM_PROMPT:harness.SYSTEM_PROMPT+=addition
    if review:
        original=harness._submit_missing
        def missing(payload):
            # Keep every original check except the explicitly inapplicable pose.
            return [v for v in original(payload) if v!='render an open / swept pose (pose= or a *_open view)']
        harness._submit_missing=missing
    return True
