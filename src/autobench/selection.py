"""Version-bound researcher selection, resolved by server rather than prompt text."""
import hashlib,json
from pathlib import Path
from .jobs import Conflict,digest


def candidate_content(store,project,build_id,aid):
    from .store import identifier
    identifier(build_id);identifier(aid)
    record=json.loads((store.root/'builds'/build_id/'build.json').read_text())
    if record['project']!=project:raise Conflict('候选物体不属于当前项目')
    item=record['assets'][aid];case=Path(item.get('native_status',{}).get('case') or item.get('result',{}).get('case','')).resolve()
    if not case.is_relative_to(store.root):raise Conflict('候选来源不在工作区')
    hashfile=lambda p:hashlib.sha256(p.read_bytes()).hexdigest()
    original=case
    # Repairs must not make the earlier inspectable object disappear. Prefer
    # a fresh candidate; otherwise expose a verified archived version as history.
    for version in [case]+sorted((case/'repair_history').glob('round_*'),reverse=True):
        version=version.resolve()
        if not version.is_relative_to(original):continue
        folder=version/'candidate'
        try:
            manifest=json.loads((folder/'manifest.json').read_text())
            if hashfile(version/'model.py')!=manifest['model_sha256']:continue
            if not (folder/'object.urdf').is_file():continue
        except (OSError,ValueError,KeyError):continue
        case=version;break
    else:raise Conflict('尚无源码和导出匹配的可查看候选，请等待编译结果')
    historical=case!=original
    lineage={}
    plan_asset=next((a for a in record.get('plan',{}).get('assets',[]) if a['id']==aid),{})
    source=plan_asset.get('design_source')
    if source:
        previous=json.loads((store.root/'builds'/source['build_id']/'build.json').read_text())['assets'][source['asset_id']]['result']['content']
        baseline=store.get(project,record['origin_revision'])
        previous_ref=next(({k:a[k] for k in ('id','version','content_hash')} for a in baseline['artifacts'].values() if a['type']=='AssetBundle' and store.read_blob(a['content_hash']).get('source')==previous.get('source')),None)
        lineage={'revision_source':{**source,'artifact_ref':previous_ref,'scope':'Unaccepted directed candidate; prior source preserved'}}
    return {'id':aid,'source_exports':str(folder),'candidate_id':manifest['candidate_id'],
        'source':{'path':str(folder/'object.urdf'),'sha256':hashfile(folder/'object.urdf')},
        'manifest_sha256':hashfile(folder/'manifest.json'),'blueprint':json.loads((case/'blueprint.json').read_text()),
        'historical':historical,'archive':case.name if historical else None,**lineage,
        'scope':('修复前的历史候选 '+case.name+'；不是当前源码的生成结果。' if historical else '生成候选物体；')+'最终原生审查尚未通过。可查看和讨论，不可当作合格资产或机器人成功。'}


def native_outputs(root,project):
    owner=hashlib.sha256(project.encode()).hexdigest()[:16];rows=[]
    for path in (Path(root)/'artisan_runs'/owner).glob('*/supervisor.json'):
        record=json.loads(path.read_text())
        if record['project']!=project:continue
        state_path=path.parent/'case/artisan_run_state.json'
        if not state_path.exists():continue
        state=json.loads(state_path.read_text());bp=state.get('blueprint_checkpoint')
        if not bp:continue
        source=Path(bp['path']).resolve()
        if not source.is_relative_to(path.parent.resolve()):continue
        raw=source.read_bytes()
        if hashlib.sha256(raw).hexdigest()!=bp['sha256']:continue
        rows.append({'kind':'native_blueprint','id':record['run_id'],'hash':bp['sha256'],
            'revision':record['revision'],'status':state.get('status'),'content':json.loads(raw),
            'label':'Artisan 设计蓝图 · '+record['run_id'],'scope':'设计文档；尚非生成几何或机器人验证',
            'source_path':str(source)})
    return rows


def resolve_selection(store,project,targets):
    if not isinstance(targets,list) or len(targets)>12:raise ValueError('每次可选择最多12项产物')
    snap=store.get(project);result=[];seen=set()
    for target in targets:
        if not isinstance(target,dict):raise ValueError('无效的选择')
        kind=target.get('kind','artifact');key=(kind,target.get('id'),target.get('hash'))
        if key in seen:continue
        seen.add(key)
        if kind=='artifact':
            selected_snapshot=store.get(project,target['project_revision']) if target.get('project_revision') is not None else snap
            art=selected_snapshot['artifacts'].get(target.get('id'))
            if not art or art['content_hash']!=target.get('hash'):raise Conflict('所选产物已变化，请重新选择当前版本')
            result.append({'kind':kind,'id':art['id'],'hash':art['content_hash'],'version':art['version'],
                'type':art['type'],'freshness':art.get('freshness'),'project_revision':selected_snapshot['revision'],
                'historical':selected_snapshot['revision']!=snap['revision'],'current_ref':snap['artifacts'].get(art['id']),
                'content':store.read_blob(art['content_hash']),
                'inputs':art.get('inputs',[])})
        elif kind=='scene_instance':
            scene_id,instance_id=target['id'].split(':',1)
            art=snap['artifacts'].get(scene_id)
            if not art or art['type']!='SceneSpec' or art['content_hash']!=target.get('hash'):raise Conflict('场景实例所属版本已变化')
            scene=store.read_blob(art['content_hash'])
            instance=next((e for e in scene.get('runtime_scene',scene).get('entities',[]) if e['id']==instance_id),None)
            if not instance:raise Conflict('场景中不存在这个实例')
            asset=snap['artifacts'].get(instance.get('asset_ref'))
            result.append({'kind':kind,'id':target['id'],'project_id':project,'scene_id':scene_id,'scene_version':art['version'],
                           'instance_id':instance_id,'hash':art['content_hash'],'content':instance,
                           'asset_ref':{k:asset[k] for k in ('id','version','content_hash')} if asset else None,
                           'asset_content':store.read_blob(asset['content_hash']) if asset else None})
        elif kind in ('build_asset','build_blueprint','build_candidate'):
            from .store import identifier
            build_id,aid=target['id'].split(':',1);identifier(build_id);identifier(aid)
            record=json.loads((store.jobs.root/'builds'/build_id/'build.json').read_text())
            if record['project']!=project:raise Conflict('构建产物不属于当前项目')
            state=record['assets'][aid]
            if kind=='build_candidate':
                body=candidate_content(store,project,build_id,aid);h=digest(body)
            elif kind=='build_asset':
                if state.get('state')!='ready':raise Conflict('物体尚未生成完成')
                body=state['result']['content'];h=digest(body)
            else:
                case=Path(state.get('native_status',{}).get('case') or state.get('result',{}).get('case','')).resolve()
                if not case.is_relative_to(store.jobs.root):raise Conflict('蓝图来源不在工作区')
                raw=(case/'blueprint.json').read_bytes();h=hashlib.sha256(raw).hexdigest();body=json.loads(raw)
            if target.get('hash')!=h:raise Conflict('产物已变化，请重新选择')
            result.append({'kind':kind,'id':target['id'],'hash':h,'content':body,'build_id':build_id,'asset_id':aid})
        elif kind=='native_blueprint':
            row=next((r for r in native_outputs(store.jobs.root,project) if r['id']==target.get('id')),None)
            if not row or row['hash']!=target.get('hash'):raise Conflict('蓝图来源已变化，请重新选择')
            result.append(row)
        else:raise ValueError('不支持的选择类型')
    return result
