"""Verified imported AssetBundle conversion; conversion is not task success."""
import json
from pathlib import Path
from autobench.jobs import Conflict,digest
from autobench.store import ProjectStore


class AssetConversionTools:
    def __init__(self,workspace,paths):self.workspace=Path(workspace).resolve();self.paths=paths

    def convert(self,args,context):
        from autobench.runtime.conversion import convert_asset
        store=ProjectStore(self.workspace);snapshot=store.get(context['project'])
        if snapshot['revision']!=context['revision']:raise Conflict('Stale asset conversion request')
        selected=args['artifact_ref'];motion=args.get('motion','articulated')
        receipt='asset-conversion:'+digest([context['project'],selected]+([motion] if motion!='articulated' else []))
        with store.jobs.db() as db:old=db.execute('SELECT body FROM applications WHERE job_id=?',(receipt,)).fetchone()
        if old:
            saved=json.loads(old[0]);return {'project_revision':saved['revision'],'snapshot_hash':digest(saved),'import_receipt_id':receipt,'recovered':True}
        artifact=snapshot['artifacts'].get(selected['id'])
        if not artifact or artifact['type']!='AssetBundle' or artifact.get('freshness')=='stale':raise Conflict('Conversion requires a current imported AssetBundle')
        if artifact.get('producer',{}).get('kind')!='tool':raise Conflict('Conversion requires a tool-owned source AssetBundle')
        if any(artifact[k]!=selected[k] for k in ('id','version','content_hash')):raise Conflict('Conversion source artifact identity mismatch')
        content=store.read_blob(artifact['content_hash']);source=dict(content)
        if content.get('runtime_asset',{}).get('format')=='native_cloth':
            manifest=Path(content['runtime_asset']['manifest'])
            if not manifest.is_file():raise ValueError('Native cloth manifest is missing')
            return {'artifact_ref':selected,'project_revision':snapshot['revision'],
                    'runtime_asset':content['runtime_asset'],'imported':True,
                    'task_success':False,'reused_native_cloth':True,
                    'scope':'Cloth already uses a native asset package; load with cloth Task factory.'}
        source.setdefault('asset_id',artifact['id'])
        existing=content.get('backend_conversion',{}).get('evidence_path')
        if content.get('runtime_asset',{}).get('motion','articulated')!=motion:existing=None
        out=Path(existing).parent if existing else self.workspace/'converted'/(context['project']+'_'+digest([selected,motion])[:20])
        result=convert_asset(source,out,robolab=Path(self.paths['robolab']),
            budget_workspace=self.workspace,budget_group=context['budget_group'],timeout=args.get('timeout_s',600),motion=motion,
            usd_python=self.paths.get('usd_python',self.paths.get('scenesmith_python')))
        if result.get('job_status')!='completed' or not result.get('runtime_asset'):return {'conversion':result,'project_revision':snapshot['revision'],'imported':False,'task_success':False}
        if content.get('runtime_asset')==result['runtime_asset'] and existing:
            return {'conversion':result,'project_revision':snapshot['revision'],'artifact_ref':selected,
                    'reused_verified_conversion':True,'task_success':False}
        content['runtime_asset']=result['runtime_asset']
        content['backend_conversion']={'manifest':result.get('manifest'),'evidence_path':result.get('evidence_path'),'source_artifact':selected,
            'scope':'Actual imported URDF-to-USD conversion only; robot interaction and task acceptance require separate execution'}
        saved=store.commit(context['project'],snapshot['revision'],[{'id':artifact['id'],'type':'AssetBundle',
            'content':content,'inputs':artifact['inputs']}],
            {'kind':'tool','tool':'assets.convert','source_artifact':selected},
            reason='Bind verified imported asset to actual backend USD conversion',receipt_id=receipt)
        return {'conversion':result,'project_revision':saved['revision'],'snapshot_hash':digest(saved),
                'import_receipt_id':receipt,'artifact_ref':{k:saved['artifacts'][artifact['id']][k] for k in ('id','version','content_hash')},
                'imported':True,'task_success':False}


def register_asset_conversion_tools(registry,paths):
    service=AssetConversionTools(registry.root,paths)
    registry.register('assets.convert',{'type':'object','additionalProperties':False,'required':['artifact_ref'],
        'properties':{'artifact_ref':{'type':'object','additionalProperties':False,'required':['id','version','content_hash'],
            'properties':{'id':{'type':'string'},'version':{'type':'integer','minimum':1},
                'content_hash':{'type':'string','pattern':'^[a-f0-9]{64}$'}}},
            'motion':{'enum':['articulated','free','fixed'],'description':'articulated uses original Isaac converter; free/fixed require accepted static-rigid.v1 and CPU native USD inertia/collision audit. Use free for carried objects, fixed for immovable furniture.'},
            'timeout_s':{'type':'integer','minimum':1,'maximum':600}}},service.convert,
        'Prepare an exact imported Artisan AssetBundle for runtime and commit verified USD metadata. Select free/fixed explicitly for single rigid props/furniture. Does not prove robot task success.',context_aware=True)
    return service
