"""Persist original probe tool outputs; models cannot author native proof files."""
import hashlib,json
from pathlib import Path
from autobench.jobs import atomic_json


def collect(case):
    case=Path(case);directory=case/'reports/native_probes';directory.mkdir(parents=True,exist_ok=True)
    entries=[]
    for name in ('coding_checkpoint.json','review_checkpoint.json'):
        checkpoint=case/name
        if not checkpoint.exists():continue
        raw=checkpoint.read_bytes();body=json.loads(raw);source_hash=hashlib.sha256(raw).hexdigest()
        for message in body.get('conversation',[]):
            if message.get('role')!='tool' or message.get('name')!='probe_model':continue
            text=message.get('content','')
            if not isinstance(text,str):continue
            try:payload=json.loads(text)
            except ValueError:continue
            h=hashlib.sha256(text.encode()).hexdigest();target=directory/(h+'.json')
            if not target.exists():atomic_json(target,{'original_tool_output':payload,'provenance':{'checkpoint':name,'checkpoint_sha256':source_hash,'tool_call_id':message.get('tool_call_id'),'tool_output_sha256':h}})
            result=payload.get('result') or {}
            entries.append({'path':str(target.relative_to(case)),'tool_call_id':message.get('tool_call_id'),
                'ok':payload.get('ok'),'candidate_id':result.get('candidate_id') if isinstance(result,dict) else None,
                'result_keys':list(result) if isinstance(result,dict) else [],'artifact_sha256':result.get('artifact_sha256') if isinstance(result,dict) else None})
    unique={e['path']:e for e in entries}
    atomic_json(case/'reports/native_probe_index.json',{'kind':'persisted_original_tool_outputs','entries':list(unique.values()),'scope':'Read exact source hashes inside each output. No acceptance inferred from persistence.'})
    return list(unique.values())


def attach(harness,case,workspace,group):
    from autobench.recovery_budget import RecoveryBudget
    ledger=RecoveryBudget(workspace);authorization=ledger.for_group(group)
    if not authorization:return
    entries=collect(case);report=ledger.report(authorization)
    # Native read_file already supports candidate-relative paths. Advertise
    # their real location instead of adding another reader or a physics probe.
    files=[]
    for name in ('candidate/manifest.json','candidate/object.urdf','candidate/object.xml',
                 'candidate/object_scene.xml','candidate/physics_validation.json','reports/geometry_evidence.json'):
        path=Path(case)/name
        if path.is_file():files.append({'path':name,'sha256':hashlib.sha256(path.read_bytes()).hexdigest(),'bytes':path.stat().st_size})
    harness.SYSTEM_PROMPT+='\nNative read-only export inventory: '+json.dumps(files)+'\nUse existing read_file with these exact candidate/ paths. Bare object.xml and object_scene.xml are not at the workspace root; a missing root path does not mean the exported file is inaccessible. Read the actual files and use their hashes for exported inertia and collision-region attribution. Reading/parsing exports requires no simulator execution.\n'
    harness.SYSTEM_PROMPT+='\nRECOVERY EXECUTION POLICY (explicit v3 engineering authorization): Existing native probe outputs are automatically saved by the adapter under reports/native_probe_index.json and its listed JSON files; read those actual tool outputs instead of trying to write native reports with write_file. They remain data with their original source hashes. Do not change correct geometry just because a report path was unwritable or a report belonged to a prior candidate. Check current hashes; document exact geometry/native-file equivalence when reusing evidence. For this cup, assess loadability, rigid mass/inertia, accessible handle corridor, faithful collision regions and basic stability; no requirement for manufacturing certification or globally optimal clearance. Robot grasp is a separate later consumer acceptance and must remain pending.\n'+json.dumps({'authorization':authorization,'limits':report['limits'],'usage':report['usage'],'physical_probe_policy':"Physical checks are usage-metered without local quotas. Reuse valid source-bound evidence and run additional checks when a concrete change or uncertainty requires them. Per-job timeouts and GPU locks still apply.",'available_probe_files':entries})
