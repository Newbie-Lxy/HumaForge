#!/usr/bin/env python3
"""Command line for source claims and the existing JobStore resource queue."""
import argparse
import json
import os
from pathlib import Path
import sys

ROOT=Path(os.environ.get('AUTOBENCH_PROJECT_ROOT', str(Path(__file__).resolve().parents[1])))
sys.path.insert(0,str(ROOT/'src'))
from autobench import parallel as p
from autobench import resource_queue as q


def main():
    parser=argparse.ArgumentParser()
    sub=parser.add_subparsers(dest='op',required=True)
    sub.add_parser('init'); sub.add_parser('_controller')
    s=sub.add_parser('_run'); s.add_argument('job')
    s=sub.add_parser('claim'); s.add_argument('source'); s.add_argument('--worker',required=True)
    s.add_argument('--owner-pid',type=int,required=True); s.add_argument('--case'); s.add_argument('--revision'); s.add_argument('--env-file',type=Path)
    s=sub.add_parser('assignments'); s.add_argument('--worker')
    for name in ('release','checkpoint'):
        s=sub.add_parser(name); s.add_argument('source'); s.add_argument('--token',default=os.environ.get('AUTOBENCH_CLAIM_TOKEN')); s.add_argument('--file',type=Path)
    s=sub.add_parser('submit'); s.add_argument('--worker',required=True); s.add_argument('--source',required=True)
    s.add_argument('--resource',choices=['gpu','native_cpu','cpu'],default='gpu'); s.add_argument('--required-mib',type=int,default=9000)
    s.add_argument('--result'); s.add_argument('--key'); s.add_argument('--timeout',type=float); s.add_argument('--cwd'); s.add_argument('command',nargs=argparse.REMAINDER)
    s=sub.add_parser('status'); s.add_argument('job',nargs='?');s.add_argument('--worker')
    s=sub.add_parser('wait'); s.add_argument('job'); s.add_argument('--seconds',type=float); s.add_argument('--stream',action='store_true')
    s=sub.add_parser('cancel'); s.add_argument('job')
    s=sub.add_parser('merge'); s.add_argument('path',type=Path); s.add_argument('patch',type=Path)
    s=sub.add_parser('lesson'); s.add_argument('file',type=Path)
    s=sub.add_parser('request-fix'); s.add_argument('--worker',required=True); s.add_argument('file',type=Path)
    s=sub.add_parser('publish'); s.add_argument('source'); s.add_argument('--worker',required=True); s.add_argument('--revision',required=True); s.add_argument('--manifest',type=Path,required=True); s.add_argument('--evidence',type=Path,required=True)
    a=parser.parse_args(); result=None
    if a.op=='init': result=p.initialize()
    elif a.op=='_controller': return q.controller()
    elif a.op=='_run': return q.run(a.job)
    elif a.op=='claim':
        result=p.claim(a.source,a.worker,a.owner_pid,a.case,a.revision)
        if a.env_file:
            import shlex
            a.env_file.parent.mkdir(parents=True,exist_ok=True)
            a.env_file.write_text(''.join('export '+k+'='+shlex.quote(v)+'\n' for k,v in {
                'AUTOBENCH_WORKER':a.worker,'AUTOBENCH_SOURCE':a.source,'AUTOBENCH_CLAIM_TOKEN':result['claim_token'],
                'PYTHONPATH':str(ROOT/'src')}.items()))
    elif a.op=='assignments':
        result=json.loads((p.STATE/'assignments.json').read_text())
        if a.worker: result={k:v for k,v in result['sources'].items() if v['worker']==a.worker}
    elif a.op in ('release','checkpoint'): result=p.progress(a.source,a.token,json.loads(a.file.read_text()) if a.file else None,a.op=='release')
    elif a.op=='submit':
        command=a.command[1:] if a.command[:1]==['--'] else a.command
        if not command: parser.error('A real command is required after --')
        env={k:os.environ[k] for k in ('PYTHONPATH','AUTOBENCH_CLAIM_TOKEN','CUDA_VISIBLE_DEVICES','ROBOLAB_VULKAN_COMPAT') if k in os.environ}
        result=q.submit(command,a.worker,a.source,a.resource,a.required_mib,a.result,a.cwd,env,a.key,a.timeout)
    elif a.op=='status':
        result=q.get(a.job) if a.job else q.jobs()
        if a.worker and not a.job:result=[j for j in result if j['worker']==a.worker]
    elif a.op=='wait': result=q.wait(a.job,a.seconds,a.stream)
    elif a.op=='cancel': result=q.cancel(a.job)
    elif a.op=='merge': result=p.merge_json(a.path,json.loads(a.patch.read_text()))
    elif a.op=='lesson': result=p.append_lesson(a.file.read_text())
    elif a.op=='request-fix':
        import uuid
        dest=p.STATE/'requests'/(a.worker+'_'+uuid.uuid4().hex+a.file.suffix)
        dest.write_bytes(a.file.read_bytes()); result={'request':str(dest)}
    elif a.op=='publish':
        p.authorize(a.source,a.worker)
        m=json.loads(a.manifest.read_text()); evidence=json.loads(a.evidence.read_text())
        if m.get('validation_status')!='accepted' or evidence.get('pass') is not True:
            raise ValueError('Existing full acceptance manifest and passing original-scope evidence required')
        files=m.get('files',m.get('asset_files',{})); usd=files.get('usd')
        if not usd or not (a.manifest.parent/usd).is_file(): raise ValueError('USD unavailable')
        if a.source not in m.get('source_catalog_ids',[]): raise ValueError('Manifest source mismatch')
        import hashlib
        assignment=json.loads((p.STATE/'assignments.json').read_text())['sources'][a.source]
        case=Path(assignment['case'] or '')
        if not assignment['case'] or not (case/'acceptance.json').is_file():
            raise ValueError('Original native acceptance is required; set the actual case in the claim')
        native=json.loads((case/'acceptance.json').read_text())
        candidate=json.loads((case/'candidate/manifest.json').read_text())
        if native.get('status')!='accepted_asset' or native.get('candidate_id')!=candidate.get('candidate_id'):
            raise ValueError('Native acceptance/candidate identity mismatch')
        if candidate.get('model_sha256')!=hashlib.sha256((case/'model.py').read_bytes()).hexdigest():
            raise ValueError('Native source changed after acceptance')
        validation_paths=[a.manifest.parent/v for k,v in files.items() if k in ('validation_result','validation','actual_validation','actual_result','physics_result') and isinstance(v,str)]
        if a.evidence.resolve() not in [x.resolve() for x in validation_paths]:
            raise ValueError('Evidence must be the original accepted manifest validation reference')
        key=a.source+':'+a.revision+':'+hashlib.sha256(a.evidence.read_bytes()).hexdigest()
        record=dict(source=a.source,revision=a.revision,manifest=str(a.manifest.resolve()),evidence=str(a.evidence.resolve()),manifest_sha256=hashlib.sha256(a.manifest.read_bytes()).hexdigest())
        ledger=p.STATE/'publications.json'
        with p.locked(p.BATCH/'.report.lock'):
            data=json.loads(ledger.read_text()) if ledger.exists() else {}
            if key in data and data[key]!=record:raise ValueError('Conflicting publication for the same source/revision/evidence')
            data[key]=record
            from autobench.jobs import atomic_json
            atomic_json(ledger,data);result=data
        # Keep original catalog/acceptance validators authoritative; publish never fabricates them.
        import subprocess
        subprocess.run([str(ROOT/'.venv/bin/python'),str(ROOT/'scripts/humanoid_unified_handoff.py')],check=True)
    print(json.dumps(result,ensure_ascii=False,indent=2))
    if a.op=='wait' and result['state']=='failed': return result['exit_code'] or 1
    return 0

if __name__=='__main__':
    raise SystemExit(main())
