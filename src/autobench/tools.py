"""Explicit tool allowlist and durable effects, shared by every model driver."""
from pathlib import Path
import json,time,uuid,inspect,hashlib
from jsonschema import validate
from .jobs import JobStore,canonical,digest,atomic_json,Conflict

class ToolRegistry:
    def __init__(self,workspace):
        self.root=Path(workspace);self.jobs=JobStore(workspace);self.tools={}
        with self.jobs.db() as db:
            db.execute('CREATE TABLE IF NOT EXISTS effects(id TEXT PRIMARY KEY,digest TEXT,state TEXT,result TEXT)')
    def register(self,name,parameters,callback,description='',budget_kind=None,context_aware=False):
        if name in self.tools:raise ValueError('Duplicate tool name')
        self.tools[name]={'schema':parameters,'callback':callback,'description':description,'budget_kind':budget_kind,'context_aware':context_aware}
    def contracts(self):
        return [{'name':k,'parameters':v['schema'],'description':v['description']} for k,v in self.tools.items()]
    def execute(self,request,*,project,revision,budget_group=None):
        name=request['name'];arguments=request.get('arguments',{});call_id=request['id']
        if name not in self.tools:raise ValueError('Unregistered tool '+name)
        tool=self.tools[name];validate(arguments,tool['schema'])
        key=digest([project,revision,call_id]);signature=digest([name,arguments])
        try:implementation=inspect.getsource(tool['callback'])
        except (OSError,TypeError):implementation=repr(tool['callback'].__code__.co_code)
        implementation_digest=hashlib.sha256(implementation.encode()).hexdigest()
        branch=f'{project}:{name}:{signature}:{implementation_digest}'
        failure_key=digest([branch,revision,'tool_failed'])
        with self.jobs.db() as db:
            old=db.execute('SELECT * FROM effects WHERE id=?',(key,)).fetchone()
            if old:
                if old['digest']!=signature:raise Conflict('Tool id reused with changed inputs')
                if old['state']=='completed':return json.loads(old['result'])
                raise Conflict('Interrupted or failed effect requires inspection/new evidence; not automatically repeated')
            failure=db.execute('SELECT paused FROM failures WHERE key=?',(failure_key,)).fetchone()
            if failure and failure[0]:raise Conflict('Branch paused after three failures without new evidence/implementation')
            row=db.execute('SELECT revision FROM projects WHERE id=?',(project,)).fetchone()
            if row and row[0]!=revision:raise Conflict('Tool request from stale revision')
            if tool['budget_kind']:self.jobs._charge(db,budget_group or project,tool['budget_kind'],1)
            db.execute('INSERT INTO effects VALUES(?,?,?,?)',(key,signature,'running',None))
        start=time.monotonic()
        try:
            context={'project':project,'revision':revision,'budget_group':budget_group or project,'workspace':str(self.root.resolve())}
            output=tool['callback'](arguments,context) if tool['context_aware'] else tool['callback'](arguments)
            report={'tool':name,'arguments':arguments,'output':output,'job_status':'completed',
                    'producer':{'kind':'tool'},'elapsed_s':time.monotonic()-start,'project':project,'revision':revision}
            state='completed'
        except Exception as exc:
            report={'tool':name,'job_status':'failed','error':str(exc),'error_type':type(exc).__name__,
                    'producer':{'kind':'tool'},'elapsed_s':time.monotonic()-start,'project':project,'revision':revision}
            state='failed'
        with self.jobs.db() as db:db.execute('UPDATE effects SET state=?,result=? WHERE id=?',(state,canonical(report),key))
        if state=='failed':
            report['branch_progress']=self.jobs.record_progress(branch,revision,'tool_failed',
                [report['error_type'],report['error']],implementation_digest)
        atomic_json(self.root/'tool_runs'/key/'report.json',report)
        return report

def default_registry(workspace,paths):
    from .registry import ResourceRegistry
    from .runtime import BackendAdapter
    reg=ToolRegistry(workspace)
    from .runtime.authoring import describe_authoring
    reg.register('runtime.describe',{'type':'object','additionalProperties':False,'properties':{}},lambda args:describe_authoring(),
        'Read the actual authoring contract and supported controllers/scoring; inspect before authoring execution artifacts. Examples are not completed user artifacts.')
    from .build_pipeline import resource_search_summary,inspect_resource,RESOURCE_QUERY_SCHEMA
    reg.register('resources.search',RESOURCE_QUERY_SCHEMA,lambda args:resource_search_summary(workspace,paths,args),
                 'Search compact local resource summaries, default 8 and maximum 20. Use resources.inspect for a selected complete contract; unknown fields remain unknown.')
    reg.register('resources.inspect',{'type':'object','additionalProperties':False,'required':['resource_id'],
        'properties':{'resource_id':{'type':'string','minLength':1}}},lambda args:inspect_resource(workspace,paths,args['resource_id']),
        'Read the complete current source contract for one exact resource ID returned by search.')
    def backend(args,context):
        args=dict(args)
        args['budget_group']=context['budget_group']
        args['budget_workspace']=context['workspace']
        from .store import ProjectStore
        try:snap=ProjectStore(context['workspace']).get(context['project'])
        except KeyError:snap=None
        if snap:
            identity={'project_id':context['project'],'project_revision':context['revision'],'snapshot_hash':digest(snap)}
            for key,value in identity.items():
                if key in args and args[key]!=value:raise Conflict('Run request does not match selected project snapshot: '+key)
                args[key]=value
        import yaml
        limits=yaml.safe_load((Path(__file__).resolve().parents[2]/'configs/budgets.yaml').read_text())['tool_timeout_seconds']
        maximum=limits.get(args['backend'],limits['default'])
        if args.get('wall_timeout_s',maximum)>maximum:raise ValueError('Requested timeout exceeds configured backend limit')
        args.setdefault('wall_timeout_s',maximum)
        out=Path(workspace)/'runs'/uuid.uuid4().hex
        from .runtime.receipts import execute_compiled
        return execute_compiled(args,out,paths,store=ProjectStore(context['workspace']) if snap else None,snapshot=snap)
    reg.register('backend.run',{'type':'object','required':['backend','robot','task','assets','protocol']},backend,
                 'Run registered actual simulator with explicit protocol; result is not necessarily task success.',context_aware=True)
    def compile_project(args,context):
        from .compiler import compile_project as compile_selected_project
        from .store import ProjectStore
        store=ProjectStore(context['workspace']);snapshot=store.get(context['project'],context['revision'])
        return compile_selected_project(store,snapshot,Path(workspace)/'compiled'/uuid.uuid4().hex,task_family=args.get('task_family','auto'),case_id=args.get('case_id'))
    reg.register('project.compile',{'type':'object','properties':{'task_family':{'type':'string'},'case_id':{'type':'string'}},'additionalProperties':False},compile_project,'Compile exact current snapshot with auto/declarative/bound_cabinet_close family; reject unsupported semantics or stale dependencies.',context_aware=True)
    def materialize_scene(args,context):
        from .runtime.scene_build import materialize
        from .store import ProjectStore
        return materialize(ProjectStore(context['workspace']),context['project'],paths,args.get('scene_id','scene.layout'))
    reg.register('scene.materialize',{'type':'object','additionalProperties':False,'properties':{'scene_id':{'type':'string'}}},materialize_scene,
        'Compose actual USD from the authored SceneSpec and exact native AssetBundles. No new asset generator, simulator step or model call.',context_aware=True)
    def import_native_asset(args,context):
        from .runtime.scene_build import import_native_asset
        from .store import ProjectStore
        return import_native_asset(ProjectStore(context['workspace']),context['project'],paths,args['resource_id'],args['artifact_id'])
    reg.register('assets.import_native',{'type':'object','additionalProperties':False,'required':['resource_id','artifact_id'],
        'properties':{'resource_id':{'type':'string'},'artifact_id':{'type':'string'}}},import_native_asset,
        'Import a packaged library asset or a native object/fixture, preserving its geometry, joints, materials and source identity in a metre-stage composition.',context_aware=True)
    def inspect_project(args):
        from .store import ProjectStore,identifier
        identifier(args['project_id']);source_store=ProjectStore(workspace);snapshot=source_store.get(args['project_id'])
        selected=args.get('artifact_ids') or [a for a,e in snapshot['artifacts'].items() if e['type'] not in ('CheckReport','RunManifest')]
        evidence_details={}
        for aid in selected:
            entry=snapshot['artifacts'][aid]
            if entry['type']=='AssetBundle' and entry.get('producer',{}).get('kind')=='tool':
                from .runtime.conversion import inspect_conversion
                evidence_details[aid]={'conversion':inspect_conversion(source_store.read_blob(entry['content_hash']))}
            elif entry['type']=='RunManifest':
                from .runtime.receipts import inspect_run_evidence
                content=source_store.read_blob(entry['content_hash'])
                evidence_details[aid]=inspect_run_evidence(source_store,content)
            elif entry['type']=='CheckReport' and aid.startswith('check.run.'):
                run_id=aid.removeprefix('check.')
                if run_id in snapshot['artifacts']:
                    from .runtime.receipts import inspect_run_evidence
                    evidence_details[aid]=inspect_run_evidence(source_store,source_store.read_blob(snapshot['artifacts'][run_id]['content_hash']))
        return {'project_id':snapshot['id'],'revision':snapshot['revision'],'evidence_details':evidence_details,'artifacts':{a:{'entry':snapshot['artifacts'][a],
            'content':source_store.read_blob(snapshot['artifacts'][a]['content_hash'])} for a in selected},
            'scope':'Read-only prior specifications; importing sources does not transfer any old task success or checks.'}
    reg.register('project.inspect',{'type':'object','additionalProperties':False,'required':['project_id'],
        'properties':{'project_id':{'type':'string'},'artifact_ids':{'type':'array','maxItems':12,'items':{'type':'string'}}}},inspect_project,
        'Read source project specifications identified by resource provenance. Selected converted assets include hash-verified native conversion reports and collision mappings under evidence_details. Use artifact_ids to inspect exact geometry bindings, task, score and protocol. Do not copy old checks as new evidence.')
    from .providers.artisan_tools import register_artisan_tools
    from .providers.scenesmith_tools import register_scenesmith_tools
    if paths.get('artisan'):register_artisan_tools(reg,paths)
    if paths.get('scenesmith'):register_scenesmith_tools(reg,paths)
    from .build_pipeline import register_build_tools
    register_build_tools(reg,paths)
    if paths.get('robolab'):
        from .providers.assets_tools import register_asset_conversion_tools
        register_asset_conversion_tools(reg,paths)
        from .providers.cloth_tools import register_cloth_tools
        register_cloth_tools(reg,paths)
    return reg
