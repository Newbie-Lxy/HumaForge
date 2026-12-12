"""Attach observed runs to their exact inputs; never promote them to release checks."""
import hashlib
import json
from pathlib import Path
from autobench.jobs import atomic_json, digest, Conflict


def execute_compiled(request, directory, paths, *, store=None, snapshot=None):
    """Shared service/CLI execution of a frozen compiler request."""
    from .backends import BackendAdapter
    manifest=BackendAdapter(paths).run(request,Path(directory))
    recorded=json.loads((Path(directory)/'request.json').read_text())
    return finish_run_receipt(recorded,directory,paths,manifest,store=store,snapshot=snapshot)


def finish_run_receipt(request,directory,paths,manifest,*,store=None,snapshot=None):
    """Audit/attach already recorded execution without running another episode."""
    directory=Path(directory)
    if hashlib.sha256((directory/'request.json').read_bytes()).hexdigest()!=manifest['request_sha256']:
        raise Conflict('Recorded execution request changed')
    if json.loads((directory/'request.json').read_text())!=request:
        raise Conflict('Receipt request differs from recorded execution')
    if request['task']=='bound_cabinet_close' and manifest.get('exit_code')==0:
        manifest=dict(manifest,independent_audit=audit_bound_run(directory,paths))
    if request['task']=='declarative' and manifest.get('exit_code')==0:
        from .audit import audit_run
        try:
            audit=audit_run(Path(directory),Path(directory)/'independent_audit.json')
            manifest=dict(manifest,independent_audit={'state':'completed',**audit})
        except Exception as exc:
            manifest=dict(manifest,independent_audit={'state':'failed','diagnostic':str(exc)})
    if store is not None and snapshot is not None:
        manifest=dict(manifest,project_receipt=register_run(store,snapshot,directory,manifest))
    atomic_json(directory/'completed_receipt.json',manifest)
    return manifest


def register_run(store, snapshot, directory, manifest):
    directory = Path(directory).resolve()
    receipt = directory / 'project_receipt.json'
    if receipt.exists():
        return json.loads(receipt.read_text())
    if (manifest.get('project_id') != snapshot['id'] or
            manifest.get('project_revision') != snapshot['revision'] or
            manifest.get('snapshot_hash') != digest(snapshot)):
        raise Conflict('Run identity differs from frozen project snapshot')
    refs=[];seen=set()
    def include(ref):
        if ref['id'] in seen:return
        entry=snapshot['artifacts'].get(ref['id'])
        if not entry or any(entry[k]!=ref[k] for k in ('version','content_hash')):raise Conflict('Run source reference differs from frozen snapshot')
        seen.add(ref['id']);refs.append({k:ref[k] for k in ('id','version','content_hash')})
        for dep in entry.get('inputs',[]):include(dep)
    inputs=manifest.get('artifact_inputs') or [{k:a[k] for k in ('id','version','content_hash')} for a in snapshot['artifacts'].values() if a['type'] not in ('CheckReport','RunManifest')]
    for ref in inputs:include(ref)
    evidence = [{'path': str(directory / 'run_manifest.json'),
                 'sha256': hashlib.sha256((directory / 'run_manifest.json').read_bytes()).hexdigest()}]
    videos = []
    for path in sorted((directory / 'simulation').glob('episode*/*.mp4')):
        videos.append({'path': str(path.resolve()), 'sha256': hashlib.sha256(path.read_bytes()).hexdigest(),
                       'episode': path.parent.name})
    passed = (manifest.get('exit_code') == 0 and manifest.get('job_status') == 'completed'
              and manifest.get('task_success') is True and manifest.get('negative_control_pass') is True
              and manifest.get('native_summary', {}).get('same_environment_reset') is True)
    observed = 'pass' if passed else ('fail' if manifest.get('task_success') is False else 'inconclusive')
    run_id = directory.name
    content = dict(manifest, run_directory=str(directory), videos=videos)
    check = {'scope': 'runtime_observation', 'title': '本次真实运行：正例与重置停止对照',
             'outcome': observed, 'tested_project_revision': snapshot['revision'],
             'tested_snapshot_hash': digest(snapshot), 'evidence': evidence,
             'summary': '正例成功且重置停止对照未成功。' if passed else '本次运行尚未同时满足正例成功与重置停止对照。',
             'limitations': ['仅记录原生运行器报告；独立轨迹审计及资产、场景、评分、协议发布检查分别验收。',
                             '特权参考流程不代表视觉自主策略或其他任务成功。']}
    episodes=[dict(e,negative_control=e.get('negative_control',e.get('kind')=='stopped_action_failure'))
              for e in manifest.get('native_summary',{}).get('episodes',[])]
    if episodes:
        pair=any(e.get('negative_control') is True for e in episodes) and any(e.get('negative_control') is False for e in episodes)
        if not pair and all('negative_control' in e for e in episodes):
            check['title']='本次真实运行：所选回合'
            check['outcome']='pass' if manifest.get('task_success') is True and manifest.get('exit_code')==0 and manifest.get('job_status')=='completed' else 'fail' if manifest.get('task_success') is False else 'inconclusive'
            check['summary']='记录所选回合结果；本次未执行正例与停止对照的成对验收。'
        check['episode_results']=episodes
        descriptions=[]
        for e in episodes:
            hz=manifest.get('native_summary',{}).get('robot_protocol',{}).get('control_hz')
            seconds=e.get('steps',0)/hz if hz else None
            descriptions.append(('停止对照' if e.get('negative_control',e.get('episode')!=0) else '参考回合')+'：'+('成功' if e.get('success') else '未成功')+(f'，{seconds:.2f} 模拟秒' if seconds is not None else ''))
        check['summary']+=' '+ '；'.join(descriptions)+'。'
    audit=manifest.get('independent_audit',{})
    if audit.get('state')=='completed':
        check['independent_audit']=audit
        check['limitations'][0]='包含本次独立轨迹审计；资产、场景、评分、协议的完整发布检查仍分别验收。'
        consistent=audit.get('evidence_consistent',audit.get('acceptance_pass'))
        if not consistent:check['outcome']='fail'
        check['summary']+=' 原生评分逐帧重放、源文件和重置检查'+('通过。' if consistent else '未通过。')
    elif audit:
        check['outcome']='inconclusive';check['summary']+=' 独立审计未完成，请查看诊断。'
    try:
        current = store.get(snapshot['id'])
        if any(any(current['artifacts'].get(r['id'],{}).get(k)!=r[k] for k in ('version','content_hash')) for r in refs):
            raise Conflict('Run input versions changed; keep historical evidence without attaching it to new inputs')
        committed = store.commit(snapshot['id'], current['revision'], [
            {'id': 'run.' + run_id, 'type': 'RunManifest', 'content': content, 'inputs': refs},
            {'id': 'check.run.' + run_id, 'type': 'CheckReport', 'content': check, 'inputs': refs}],
            {'kind': 'tool', 'tool': 'backend.run'}, reason='保存真实运行及其准确输入；不自动发布',
            receipt_id='run:' + run_id)
        result = {'state': 'attached', 'project': snapshot['id'], 'revision': committed['revision'], 'run_id': run_id}
    except Conflict as exc:
        result = {'state': 'historical_only', 'project': snapshot['id'], 'run_id': run_id, 'reason': str(exc)}
    atomic_json(receipt, result)
    return result


def run_media(store, project, project_root):
    from urllib.parse import quote
    result = []
    snapshot = store.get(project)
    entries=sorted(snapshot['artifacts'].values(),key=lambda a:store.read_blob(a['content_hash']).get('project_revision',-1) if a['type']=='RunManifest' else -1,reverse=True)
    for entry in entries:
        if entry['type'] != 'RunManifest':
            continue
        content = store.read_blob(entry['content_hash'])
        if content.get('project_id') != project:
            continue
        for item in content.get('videos', []):
            path = Path(item['path']).resolve()
            # Only files under the workspace can be exposed by this view.
            if not path.is_relative_to(store.root) or not path.is_file():
                continue
            from ..preview_cache import verified_preview_hash
            if verified_preview_hash(path) != item['sha256']:
                continue
            relative = path.relative_to(project_root)
            episode_index=int(item['episode'].split('_')[1])
            episode=next((e for e in content.get('native_summary',{}).get('episodes',[]) if e.get('episode')==episode_index),{})
            negative=episode.get('negative_control',episode.get('kind')=='stopped_action_failure')
            label='停止动作对照' if negative else '参考控制器运行'
            result.append({'url': '/files/' + quote(str(relative)), 'kind': 'video',
                'title': '输入版本 '+str(content.get('project_revision','未知'))+' · '+label,
                'description': '核对上方本次检查结果；视频存在不等于任务成功。',
                'relationship': '历史输入已变化，须重新验收' if entry.get('freshness') == 'stale' else '当前项目的准确输入',
                'revision': content.get('project_revision'),
                'provenance': '运行 ' + Path(content['run_directory']).name[:12] + ' · SHA256 ' + item['sha256'][:12]})
    return result


def audit_bound_run(directory, paths):
    import subprocess
    directory=Path(directory).resolve()
    script=Path(__file__).resolve().parents[3]/'scripts/backend_droid_audit.py'
    output=directory/'independent_audit.json'
    command=[str(Path(paths['robolab'])/'.venv/bin/python'),str(script),'--run',str(directory),
             '--robolab',str(paths['robolab']),'--out',str(output)]
    manifest=json.loads((directory/'run_manifest.json').read_text())
    if manifest.get('task_success') is False:command.append('--expect-reference-failure')
    try:
        process=subprocess.run(command,capture_output=True,text=True,timeout=90)
        (directory/'audit.log').write_text(process.stdout+'\n'+process.stderr)
        if process.returncode!=0:raise ValueError('Offline audit failed; see audit.log')
        report=json.loads(output.read_text())
        return {'state':'completed','acceptance_pass':report['acceptance_pass'],'evidence_consistent':report.get('evidence_consistent',report['pass']),'path':str(output),
                'sha256':hashlib.sha256(output.read_bytes()).hexdigest(),'additional_simulation_runs':0}
    except (OSError,ValueError,subprocess.TimeoutExpired) as exc:
        return {'state':'failed','diagnostic':str(exc),'additional_simulation_runs':0}


def inspect_run_evidence(store, content):
    directory=Path(content.get('run_directory','')).resolve()
    if not directory.is_relative_to(store.root/'runs') or not directory.is_dir():return {}
    launch=json.loads((directory/'launch_manifest.json').read_text())
    if launch.get('project_id')!=content.get('project_id'):raise Conflict('Run evidence owner mismatch')
    details={'files':{},'runtime_source_changes_since_run':[]}
    for name in ('audit.log','independent_audit.json','simulation/summary.json'):
        path=directory/name
        if path.is_file():
            data=path.read_bytes();details['files'][name]={'sha256':hashlib.sha256(data).hexdigest(),'text':data.decode(errors='replace')[-30000:]}
    package=Path(__file__).resolve().parents[3]
    for original,old in launch.get('input_source_sha256',{}).items():
        path=Path(original).resolve()
        if path.is_relative_to(package) and path.is_file():
            current=hashlib.sha256(path.read_bytes()).hexdigest()
            if current!=old:details['runtime_source_changes_since_run'].append({'path':str(path),'run_sha256':old,'current_sha256':current})
    details['scope']='Actual stored evidence and current source hash differences. A source change alone is not proof a failure was fixed; a new run is required.'
    return details
