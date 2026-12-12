"""Explicit, same-input recovery of rejected native response envelopes.

Old decisions are immutable. A replacement is a new frozen job and never a new
model invocation. Providers validate both identities and the original evidence
on every resolution; outer coordinator decisions are deliberately unsupported.
"""
import hashlib
import copy
import json
import time
import uuid
from pathlib import Path
from autobench.jobs import Conflict,atomic_json,digest,canonical


def _clone_frozen_job(store,original,key):
    """Charge current ledger but preserve every frozen field, atomically.

    JobStore.create intentionally snapshots current policy. Recovery instead
    retains the original policy in its input and records runtime amendments in
    the separate recovery audit. Never publish an unchecked pending clone.
    """
    full_key=original['project_id']+':exact-frozen-recovery:'+key
    with store.db() as db:
        prior=db.execute('SELECT body FROM jobs WHERE key=?',(full_key,)).fetchone()
        if prior:return json.loads(prior[0])
        source=db.execute('SELECT body FROM jobs WHERE id=?',(original['job_id'],)).fetchone()
        body=json.loads(source[0]);input_body={k:v for k,v in body.items() if k not in ('job_id','input_digest','attempt','created_at')}
        if digest(input_body)!=body['input_digest'] or body['input_digest']!=original['input_digest']:
            raise Conflict('Original frozen input digest is invalid')
        current=db.execute('SELECT revision FROM projects WHERE id=?',(body['project_id'],)).fetchone()
        if not current or current[0]!=body['revision']:raise Conflict('Cannot retry a stale native revision')
        store._charge(db,body['budget_group'],'model_decisions',1)
        body.update(job_id=uuid.uuid4().hex,attempt=1,created_at=time.time())
        db.execute('INSERT INTO jobs VALUES(?,?,?,?,?,?,?,?,?,?,?)',
            (body['job_id'],body['project_id'],body['revision'],full_key,canonical(body),'pending',None,None,None,None,body['created_at']))
        store._audit(db,'exact_frozen_recovery_job_created',{'original_job_id':original['job_id'],
            'replacement_job_id':body['job_id'],'input_digest':body['input_digest'],'current_ledger_charged':True})
    atomic_json(store.root/'jobs'/body['job_id']/'job.json',body)
    return body


def _table(store):
    with store.db() as db:
        db.execute('CREATE TABLE IF NOT EXISTS native_replacements (original_id TEXT PRIMARY KEY, body TEXT NOT NULL)')


def _policy_only_difference(store,original,replacement):
    with store.db() as db:
        bodies=[json.loads(db.execute('SELECT body FROM jobs WHERE id=?',(j['job_id'],)).fetchone()[0]) for j in (original,replacement)]
    inputs=[{k:v for k,v in body.items() if k not in ('job_id','input_digest','attempt','created_at')} for body in bodies]
    if any(digest(body)!=job['input_digest'] for body,job in zip(inputs,(original,replacement))):
        raise Conflict('Runtime-policy retry input digest validation failed')
    old,new=copy.deepcopy(inputs[0]),copy.deepcopy(inputs[1])
    expected={'research_chat':180,'business':300,'native':600}
    if 'model_timeout_seconds' in old.get('budget_config',{}) or new.get('budget_config',{}).get('model_timeout_seconds')!=expected:
        raise Conflict('Only the explicitly authorized 180/300/600 timeout policy addition is permitted')
    del new['budget_config']['model_timeout_seconds']
    if old!=new:raise Conflict('Runtime-policy retry changed fields beyond the authorized timeout policy')
    return {'path':'budget_config.model_timeout_seconds','old':'absent','new':expected}


def resolve_native_job(store,job):
    _table(store)
    with store.db() as db:
        row=db.execute('SELECT body FROM native_replacements WHERE original_id=?',(job['job_id'],)).fetchone()
    if not row:return job
    record=json.loads(row[0]);original=store.get(job['job_id']);replacement=store.get(record['replacement_job_id'])
    if original['role'].split('.')[0] not in ('artisan','scenesmith'):
        raise Conflict('Recovery mapping is only valid for native providers')
    if record.get('kind')=='versioned_runtime_policy_retry':
        if original['input_digest']!=record['original_input_digest'] or replacement['input_digest']!=record['replacement_input_digest']:
            raise Conflict('Versioned native recovery input identity changed')
        _policy_only_difference(store,original,replacement)
    elif original['input_digest']!=record['input_digest'] or replacement['input_digest']!=original['input_digest']:
        raise Conflict('Native recovery input identity changed')
    if digest(original.get('result'))!=record['original_result_digest']:
        raise Conflict('Native recovery decision evidence changed')
    if hashlib.sha256(Path(record['source_path']).read_bytes()).hexdigest()!=record['source_sha256']:
        raise Conflict('Native recovery raw response changed')
    if record.get('kind') in ('interrupted_native_retry','timeout_native_retry','versioned_runtime_policy_retry','quota_native_retry'):
        if replacement['state'] not in ('pending','claimed','completed'):
            raise Conflict('Interrupted replacement is no longer consumable')
        for path,h in record['evidence_hashes'].items():
            if hashlib.sha256(Path(path).read_bytes()).hexdigest()!=h:raise Conflict('Interrupted source evidence changed')
    else:
        if digest(replacement.get('result'))!=record['replacement_result_digest']:
            raise Conflict('Native recovery decision evidence changed')
        if replacement['state']!='completed' or replacement['result']['status']!='completed':
            raise Conflict('Native replacement must already be completed')
    return replacement


def adopt_versioned_timeout_retry(store,original_id,replacement_id,*,retired_worker_pid,reason):
    """Adopt an already-started real retry with one explicitly allowed policy delta.

    No job, model call, fabricated output, or budget refund is created here.
    Different input digests are preserved and disclosed, never called identical.
    """
    if not reason:raise ValueError('Explicit versioned policy adoption reason required')
    original=store.get(original_id);replacement=store.get(replacement_id)
    resolved=resolve_native_job(store,original)
    if resolved['job_id']!=original_id:
        if resolved['job_id']!=replacement_id:raise Conflict('Original already has another replacement')
        return resolved
    if original['role'].split('.')[0] not in ('artisan','scenesmith') or original.get('result',{}).get('execution',{}).get('diagnostic')!='cli_timeout':
        raise Conflict('Versioned policy adoption requires a preserved native CLI timeout')
    difference=_policy_only_difference(store,original,replacement)
    with store.db() as db:
        records=[json.loads(row[0]) for row in db.execute('SELECT body FROM native_replacements')]
    if any(r['replacement_job_id']==original_id or r['original_job_id']==replacement_id for r in records):
        raise Conflict('Replacement retries cannot recurse')
    proof=_retired_worker_evidence(original_id,retired_worker_pid)
    folder=store.root/'jobs'/original_id/'codex_cli';metadata=folder/'metadata.json'
    evidence={str(path):hashlib.sha256(path.read_bytes()).hexdigest() for path in folder.iterdir() if path.is_file()}
    if str(metadata) not in evidence:raise Conflict('Missing original timeout metadata')
    record={'kind':'versioned_runtime_policy_retry','original_job_id':original_id,'replacement_job_id':replacement_id,
        'original_input_digest':original['input_digest'],'replacement_input_digest':replacement['input_digest'],
        'input_digests_identical':False,'only_authorized_input_difference':difference,
        'original_result_digest':digest(original['result']),'source_path':str(metadata),
        'source_sha256':evidence[str(metadata)],'evidence_hashes':evidence,'process_evidence':proof,
        'reason':reason,'retry_limit':1,'new_jobs_created_by_adoption':0,'budget_usage_refunded':False,
        'new_job_budget':'Existing real retry remains charged normally; no additional model invocation'}
    with store.db() as db:
        db.execute('INSERT INTO native_replacements VALUES(?,?)',(original_id,json.dumps(record,sort_keys=True)))
        store._audit(db,'explicit_versioned_runtime_policy_retry',record)
    atomic_json(store.root/'jobs'/replacement_id/'recovery.json',record)
    return resolve_native_job(store,original)


def _retired_worker_evidence(job_id,worker_pid):
    """Read Linux process identities; never kill or infer an invocation count."""
    if type(worker_pid) is not int or worker_pid<=0:raise ValueError('Explicit retired worker pid required')
    matches=[]
    for proc in Path('/proc').iterdir():
        if not proc.name.isdigit():continue
        try:
            stat=(proc/'stat').read_text().rsplit(')',1)[1].split()
            if stat[0]=='Z':continue
            args=[x.decode(errors='replace') for x in (proc/'cmdline').read_bytes().split(b'\0') if x]
        except (FileNotFoundError,ProcessLookupError,PermissionError):continue
        if int(proc.name)==worker_pid:raise Conflict('Prior worker is still alive; explicit drain required')
        if 'exec' in args and any('codex' in Path(x).name for x in args[:2]) and any('/jobs/'+job_id+'/' in x for x in args):
            matches.append({'pid':int(proc.name),'start_ticks':stat[19]})
    if matches:raise Conflict('Native model CLI process is still active: '+json.dumps(matches))
    return {'checked_at':time.time(),'retired_worker_pid':worker_pid,'worker_alive':False,
            'matching_codex_exec':matches,'prior_invocation_count':'unknown','prior_usage':'unknown'}


def retry_interrupted_native(store,job_id,*,retired_worker_pid,reason):
    """Explicit one-shot retry; no model execution or automatic retry is performed."""
    if not reason:raise ValueError('Explicit retry authorization reason required')
    original=store.get(job_id)
    resolved=resolve_native_job(store,original)
    if resolved['job_id']!=job_id:return resolved
    if original['role'].split('.')[0] not in ('artisan','scenesmith'):
        raise Conflict('Only native provider jobs can be retried here')
    with store.db() as db:
        records=[json.loads(row[0]) for row in db.execute('SELECT body FROM native_replacements')]
    if any(r['replacement_job_id']==job_id for r in records):raise Conflict('Replacement retries cannot recurse')
    proof=_retired_worker_evidence(job_id,retired_worker_pid)
    folder=store.root/'jobs'/job_id/'codex_cli';metadata=folder/'metadata.json'
    if not metadata.is_file():raise Conflict('Missing interrupted CLI metadata')
    if any((folder/name).exists() for name in ('events.jsonl','last_message.json')):
        raise Conflict('Completed or partial model output requires separate inspection')
    evidence={str(path):hashlib.sha256(path.read_bytes()).hexdigest() for path in folder.iterdir() if path.is_file()}
    if original['state']=='claimed':
        if original['lease_expires']<time.time():original=store.claim(job_id,worker='explicit-interruption-audit')
        old_execution=json.loads(metadata.read_text())
        failure={'job_id':job_id,'input_digest':original['input_digest'],'status':'unable','output':None,
            'execution':{'driver':'interruption_audit','job_status':'interrupted','diagnostic':'interruption_unknown',
                'model_calls':None,'usage':None,'paid_api_calls':old_execution.get('paid_api_calls'),
                'source_metadata':str(metadata),'source_metadata_sha256':evidence[str(metadata)],
                'process_evidence':proof,'reason':reason,'note':'No claim that a model call did not occur; original metadata preserved.'}}
        store.submit(job_id,failure,original['lease_token']);original=store.get(job_id)
    elif original['state']!='completed' or original.get('result',{}).get('execution',{}).get('diagnostic')!='interruption_unknown':
        raise Conflict('Only an interrupted claimed job or its preserved audit may be retried')
    replacement=_clone_frozen_job(store,original,'explicit-native-interruption:'+job_id)
    if replacement['input_digest']!=original['input_digest']:raise Conflict('Interrupted retry frozen input differs')
    record={'kind':'interrupted_native_retry','original_job_id':job_id,'replacement_job_id':replacement['job_id'],
        'input_digest':original['input_digest'],'original_result_digest':digest(original['result']),
        'source_path':str(metadata),'source_sha256':evidence[str(metadata)],'evidence_hashes':evidence,
        'process_evidence':proof,'reason':reason,'retry_limit':1,'new_job_budget':'normal model_decisions reservation; actual worker usage separately recorded'}
    with store.db() as db:
        db.execute('INSERT INTO native_replacements VALUES(?,?)',(job_id,json.dumps(record,sort_keys=True)))
        store._audit(db,'explicit_interrupted_native_retry',record)
    atomic_json(store.root/'jobs'/replacement['job_id']/'recovery.json',record)
    return resolve_native_job(store,original)


def retry_timed_out_native(store,job_id,*,retired_worker_pid,new_timeout_seconds,reason):
    """Explicit bounded timeout-policy amendment, preserving failed output."""
    if not reason or type(new_timeout_seconds) is not int or not 1<=new_timeout_seconds<=3600:
        raise ValueError('Explicit reason and finite timeout <=3600 seconds required')
    original=store.get(job_id);resolved=resolve_native_job(store,original)
    if resolved['job_id']!=job_id:return resolved
    if original['role'].split('.')[0] not in ('artisan','scenesmith'):
        raise Conflict('Only native provider timeout jobs can be retried')
    with store.db() as db:
        records=[json.loads(row[0]) for row in db.execute('SELECT body FROM native_replacements')]
    if any(r['replacement_job_id']==job_id for r in records):raise Conflict('Replacement retries cannot recurse')
    execution=original.get('result',{}).get('execution',{})
    if original['state']!='completed' or original['result']['status']!='unable' or execution.get('diagnostic')!='cli_timeout':
        raise Conflict('Preserved native cli_timeout failure required')
    old_timeout=execution.get('timeout_s')
    if not isinstance(old_timeout,(int,float)) or not 0<old_timeout<new_timeout_seconds:
        raise Conflict('Timeout retry requires a specific larger finite allowance')
    proof=_retired_worker_evidence(job_id,retired_worker_pid)
    folder=store.root/'jobs'/job_id/'codex_cli';metadata=folder/'metadata.json'
    if (folder/'last_message.json').exists():raise Conflict('Existing final reply requires separate validation instead of timeout retry')
    events=[]
    if (folder/'events.jsonl').exists():
        for line in (folder/'events.jsonl').read_text().splitlines():
            try:events.append(json.loads(line))
            except json.JSONDecodeError:events.append({'type':'partial_json_fragment'})
    if any(e.get('type')=='turn.completed' or (e.get('type')=='item.completed' and e.get('item',{}).get('type')=='agent_message') for e in events):
        raise Conflict('Partial events contain a possible final response; validate it before retry')
    evidence={str(path):hashlib.sha256(path.read_bytes()).hexdigest() for path in folder.iterdir() if path.is_file()}
    if str(metadata) not in evidence:raise Conflict('Missing native timeout metadata')
    replacement=_clone_frozen_job(store,original,'explicit-native-timeout:'+job_id)
    if replacement['input_digest']!=original['input_digest']:raise Conflict('Timeout retry frozen input differs')
    record={'kind':'timeout_native_retry','original_job_id':job_id,'replacement_job_id':replacement['job_id'],
        'input_digest':original['input_digest'],'original_result_digest':digest(original['result']),
        'source_path':str(metadata),'source_sha256':evidence[str(metadata)],'evidence_hashes':evidence,
        'process_evidence':proof,'partial_event_types':[e.get('type') for e in events],
        'final_response_recoverable':False,'reason':reason,'retry_limit':1,
        'timeout_policy_amendment':{'old_seconds':old_timeout,'new_seconds':new_timeout_seconds,
            'scope':'Explicit native worker infrastructure wall timeout; original frozen model input unchanged'},
        'new_job_budget':'normal model_decisions reservation; actual new model invocation usage recorded by worker'}
    with store.db() as db:
        db.execute('INSERT INTO native_replacements VALUES(?,?)',(job_id,json.dumps(record,sort_keys=True)))
        store._audit(db,'explicit_native_timeout_retry',record)
    atomic_json(store.root/'jobs'/replacement['job_id']/'recovery.json',record)
    return resolve_native_job(store,original)


def recover_native_envelope(store,job_id,*,reason):
    from autobench.drivers.codex_cli import _decision
    if not reason:raise ValueError('Explicit recovery reason required')
    original=store.get(job_id)
    resolved=resolve_native_job(store,original)
    if resolved['job_id']!=job_id:return resolved
    if original['role'].split('.')[0] not in ('artisan','scenesmith'):
        raise Conflict('Only native provider jobs can use envelope recovery')
    if original['state']!='completed' or original.get('result',{}).get('status')!='unable':
        raise Conflict('Recovery requires a preserved terminal unable result')
    raw_path=store.root/'jobs'/job_id/'codex_cli/last_message.json'
    raw=raw_path.read_text();normalized=_decision(original,raw)
    if normalized['status']!='completed' or normalized.get('normalization',{}).get('kind')!='native_tool_envelope.v1':
        raise Conflict('Response is not a validated native-envelope normalization')
    source_sha256=hashlib.sha256(raw_path.read_bytes()).hexdigest()
    replacement=_clone_frozen_job(store,original,'native-envelope-recovery:'+job_id+':'+source_sha256)
    if replacement['input_digest']!=original['input_digest']:
        raise Conflict('Current creation policy differs from frozen input; refusing replacement')
    normalized.update(job_id=replacement['job_id'],input_digest=replacement['input_digest'],
        execution={'driver':'deterministic_native_envelope_adapter','model_calls':0,'wrapper_model_calls':0,
            'paid_api_calls':0,'source_job_id':job_id,'source_execution_digest':digest(original['result'].get('execution')),
            'source_raw_response':str(raw_path),'source_raw_sha256':source_sha256,
            'reason':reason,'usage':None,'usage_note':'Original model usage remains on source job; no new model invocation.'})
    claimed=store.claim(replacement['job_id'],worker='deterministic-native-envelope-recovery')
    if claimed['state']=='completed':
        if claimed['result']!=normalized:raise Conflict('Conflicting native recovery result')
    else:store.submit(replacement['job_id'],normalized,claimed['lease_token'])
    record={'original_job_id':job_id,'replacement_job_id':replacement['job_id'],
        'input_digest':original['input_digest'],'original_result_digest':digest(original['result']),
        'replacement_result_digest':digest(normalized),'source_path':str(raw_path),
        'source_sha256':source_sha256,'reason':reason,'model_calls':0}
    with store.db() as db:
        prior=db.execute('SELECT body FROM native_replacements WHERE original_id=?',(job_id,)).fetchone()
        if prior and json.loads(prior[0])!=record:raise Conflict('Conflicting native replacement mapping')
        db.execute('INSERT OR IGNORE INTO native_replacements VALUES(?,?)',(job_id,json.dumps(record,sort_keys=True)))
        store._audit(db,'native_envelope_recovery',record)
    atomic_json(store.root/'jobs'/replacement['job_id']/'recovery.json',record)
    return resolve_native_job(store,original)


def retry_quota_native(store,job_id,*,recovery_probe_job_id,reason):
    """One explicit retry after a later successful call proves quota is available."""
    if not reason:raise ValueError('Explicit quota recovery reason required')
    original=store.get(job_id);resolved=resolve_native_job(store,original)
    if resolved['job_id']!=job_id:return resolved
    if original['role'].split('.')[0] not in ('artisan','scenesmith'):raise Conflict('Only native provider jobs')
    with store.db() as db:
        records=[json.loads(r[0]) for r in db.execute('SELECT body FROM native_replacements')]
    if any(r['replacement_job_id']==job_id for r in records):raise Conflict('Replacement retries cannot recurse')
    if original['state']!='completed' or original.get('result',{}).get('execution',{}).get('diagnostic')!='cli_nonzero_exit':
        raise Conflict('Preserved CLI failure required')
    folder=store.root/'jobs'/job_id/'codex_cli';events=folder/'events.jsonl'
    data=[json.loads(line) for line in events.read_text().splitlines()]
    errors=[str(e.get('error',{}).get('message',''))+' '+str(e.get('message','')) for e in data if e.get('type') in ('error','turn.failed')]
    if not any('usage limit' in e.lower() for e in errors):raise Conflict('No actual subscription quota error')
    if any(e.get('type')=='turn.completed' or e.get('item',{}).get('type')=='agent_message' for e in data):raise Conflict('Existing model response requires inspection')
    probe=store.get(recovery_probe_job_id)
    if probe['created_at']<=original['created_at'] or probe.get('result',{}).get('status')!='completed':raise Conflict('Later successful probe required')
    metadata=store.root/'jobs'/recovery_probe_job_id/'codex_cli/metadata.json'
    proof=json.loads(metadata.read_text())
    if proof.get('exit_code')!=0 or proof.get('authentication')!='chatgpt_subscription' or not proof.get('tokens'):raise Conflict('Actual subscription CLI usage evidence required')
    evidence={str(p):hashlib.sha256(p.read_bytes()).hexdigest() for p in folder.iterdir() if p.is_file()}
    evidence[str(metadata)]=hashlib.sha256(metadata.read_bytes()).hexdigest()
    replacement=_clone_frozen_job(store,original,'explicit-native-quota:'+job_id)
    record={'kind':'quota_native_retry','original_job_id':job_id,'replacement_job_id':replacement['job_id'],
        'input_digest':original['input_digest'],'original_result_digest':digest(original['result']),
        'source_path':str(events),'source_sha256':evidence[str(events)],'evidence_hashes':evidence,
        'reason':reason,'retry_limit':1,'recovery_probe_job_id':recovery_probe_job_id,
        'new_job_budget':'Normal reservation; no refund or budget increase; no paid API fallback'}
    with store.db() as db:
        db.execute('INSERT INTO native_replacements VALUES(?,?)',(job_id,json.dumps(record,sort_keys=True)))
        store._audit(db,'explicit_native_quota_retry',record)
    atomic_json(store.root/'jobs'/replacement['job_id']/'recovery.json',record)
    return resolve_native_job(store,original)
