from pathlib import Path
import copy,hashlib,shutil
import json, time
from .jobs import JobStore, atomic_json, digest, Conflict
from .store import ProjectStore

ROLES = ('intent','scene_resources','task','scoring_validation','review')
PLAN_SCHEMA = {'type':'object','required':['artifacts','next_jobs','rationale','unmapped_requirements'],
 'properties':{'artifacts':{'type':'array','items':{'type':'object','required':['id','type','content'],
  'properties':{'id':{'type':'string'},'type':{'type':'string'},'content':{'type':'object'},'inputs':{'type':'array'},'input_ids':{'type':'array','items':{'type':'string'}}}}},
  'next_jobs':{'type':'array','items':{'type':'object','required':['role','objective'],'properties':{'role':{'enum':list(ROLES)},'objective':{'type':'string'}}}},
  'rationale':{'type':'string'},'unmapped_requirements':{'type':'array'},'tool_requests':{'type':'array'},'locks':{'type':'array','items':{'type':'string'}}}}

class Coordinator:
    def __init__(self, workspace, paths=None):
        self.store=ProjectStore(workspace); self.jobs=self.store.jobs
        self.root=Path(workspace)
        self.paths=paths

    def continuation(self, job):
        """Carry requirements forward without recursively replaying inventories.

        Original work orders and tool receipts stay immutable on disk. The next
        model gets the current snapshot, latest feedback and original requirements.
        """
        layers=[]; layer=job.get('context',{})
        while isinstance(layer,dict):
            layers.append(layer); layer=layer.get('previous_context')
        retained={}
        excluded={'previous_context','snapshot','artifact_contents','tool_feedback','role_prompt','previous_job','validation_feedback'}
        for layer in reversed(layers):
            retained.update({k:copy.deepcopy(v) for k,v in layer.items() if k not in excluded})
        # Keep bounded, source-labelled discoveries across tool turns. Dropping
        # every previous result makes a model repeatedly rediscover an asset
        # after reading its protocol. Never recursively embed prior work orders.
        cache={}
        discovery_layers=[(job['job_id'],layer) for layer in layers]
        prior=job.get('context',{}).get('previous_job',{}).get('job_id');seen={job['job_id']}
        for _ in range(12):
            if not prior or prior in seen:break
            seen.add(prior)
            try:ancestor=self.jobs.get(prior)
            except KeyError:break
            ancestor_context=ancestor.get('context',{})
            discovery_layers.append((prior,ancestor_context))
            prior=ancestor_context.get('previous_job',{}).get('job_id')
        read_tools={'resources.search','resources.inspect','scenes.search','project.inspect','runtime.describe','build.status'}
        for source_job,layer in reversed(discovery_layers):
            for item in layer.get('discovery_context',[]):cache[item['key']]=copy.deepcopy(item)
            for feedback in layer.get('tool_feedback',[]):
                if feedback.get('tool') not in read_tools or feedback.get('job_status')!='completed':continue
                output=feedback.get('output');encoded=json.dumps(output,ensure_ascii=False)
                key=digest([feedback['tool'],feedback.get('arguments',{})])
                cache[key]={'key':key,'tool':feedback['tool'],'arguments':feedback.get('arguments',{}),
                    'observed_revision':feedback.get('revision'),'source_job':source_job,
                    'output':copy.deepcopy(output) if len(encoded)<=90000 else None,
                    'output_sha256':digest(output),'truncated':len(encoded)>90000,
                    'scope':'Historical read-only discovery; current input source hashes must still be checked at import/compile.'}
        chosen=[];size=0
        for item in reversed(list(cache.values())):
            cost=len(json.dumps(item,ensure_ascii=False))
            if size+cost>220000 or len(chosen)>=12:continue
            chosen.append(item);size+=cost
        if chosen:retained['discovery_context']=list(reversed(chosen))
        retained['previous_job']={'job_id':job['job_id'],'input_digest':job['input_digest'],
                                  'note':'Full prior tool receipts remain in the immutable work order and applied receipt.'}
        return retained

    def create_job(self, project, revision, role, objective, context=None, **kwargs):
        if role not in ROLES: raise ValueError('Unknown business role')
        base=Path(__file__).resolve().parents[2]
        prompt=(base/'prompts'/f'{role}.txt').read_text()
        contracts=[]
        if self.paths is not None:
            from .tools import default_registry
            contracts=default_registry(self.root,self.paths).contracts()
        if kwargs.get('surface')=='research_chat':
            contracts=[]  # Discussion never grants generation or simulation tool authority.
        media=[]
        context=copy.deepcopy(context or {})
        proposal_id=context.get('stage_confirmation',{}).get('proposal_id')
        if kwargs.get('surface')=='research_build' and proposal_id:
            try:proposal_job=self.jobs.get(proposal_id)
            except KeyError:proposal_job={}
            if proposal_job.get('media'):
                if proposal_job['project_id']!=project or (proposal_job['revision']!=revision and not context.get('previous_job')):raise Conflict('Confirmed view belongs to a different input revision')
                context.setdefault('attachments',{})['media']=proposal_job['media']
                context['confirmed_view_provenance']={'job_id':proposal_id,'input_revision':proposal_job['revision'],'historical':proposal_job['revision']!=revision,'input_digest':proposal_job['input_digest'],'sha256':[m['sha256'] for m in proposal_job['media']]}
        if context.get('snapshot'):
            context['artifact_contents']={aid:self.store.read_blob(art['content_hash']) for aid,art in context['snapshot']['artifacts'].items()}
        if kwargs.get('surface')=='research_chat' and context.get('selected_artifact_inspection'):
            from .review_context import focus_visual_review
            context=focus_visual_review(context)
        from .review_context import compact_business_context
        context=compact_business_context(context)
        for item in context.get('attachments',{}).get('media',[]):
            source=Path(item['path']).resolve()
            if source.suffix.lower() not in {'.png','.jpg','.jpeg','.webp'}:raise ValueError('Unsupported reference media format')
            h=hashlib.sha256(source.read_bytes()).hexdigest()
            if item.get('sha256') and item['sha256']!=h:raise Conflict('Frozen media identity mismatch')
            target=self.root.resolve()/'media'/(h+source.suffix.lower());target.parent.mkdir(exist_ok=True)
            if not target.exists():shutil.copy2(source,target)
            media.append({'path':str(target),'sha256':h,'mime_type':item.get('mime_type','image/jpeg' if source.suffix.lower() in {'.jpg','.jpeg'} else 'image/'+source.suffix[1:].lower())})
        if context.get('attachments',{}).get('media'):context['attachments']['media']=media
        return self.jobs.create(project,revision,role,objective,
            context={'role_prompt':prompt,**(context or {})},
            output_schema=kwargs.pop('output_schema',PLAN_SCHEMA),
            allowed_tools=contracts,media=media,constraints=context.get('snapshot',{}).get('locks',{}),prompt_version='1',prompt_digest=digest(prompt),**kwargs)

    def request(self, project, text, context=None):
        try:
            snap=self.store.get(project)
            kind='change'
        except KeyError:
            snap=self.store.create(project,text); kind='create'
        return self.create_job(project,snap['revision'],'intent',text,
          context={'request_kind':kind,'snapshot':snap,'attachments':context or {},
            'instructions':'Understand all requirements semantically. Preserve unknowns, constraints and locks. Produce IntentSpec/MeasurementSpec or ChangeRequest. Never assert physical checks. Tools and subsequent roles are requested explicitly.'},
          output_schema=PLAN_SCHEMA)

    def apply(self, job_id):
        job=self.jobs.get(job_id)
        if job['state']!='completed': return {'state':'waiting_model','job_id':job_id}
        if job.get('surface')=='research_chat':
            return {'state':'conversation_only','job_id':job_id,'message':'这是讨论回复；确认方案后才创建独立构建工作单。'}
        result=job['result']
        driver=dict(job['driver'])
        actual=result.get('execution',{})
        if actual.get('driver')=='api':
            driver['kind']='api'
            for key,source in [('protocol','protocol'),('model','model_requested')]:
                if actual.get(source):driver[key]=actual[source]
        attachments=copy.deepcopy(job.get('context',{}).get('attachments',{}))
        if job.get('media'):attachments['media']=job['media']
        marker=self.root/'applied'/f'{job_id}.json'
        if marker.exists(): return json.loads(marker.read_text())
        # Frozen product-stage authorization is independent of model suggestions.
        if job.get('surface')=='research_build':
            scope=job.get('context',{}).get('approved_scope')
            violation=None
            for request in result.get('tool_requests',[]):
                if request.get('name')=='backend.run':violation='试跑需要单独确认，本阶段没有启动机器人回合。'
                if scope is not None:
                    args=request.get('arguments',{});allowed=set(scope.get('artifact_ids',[]));name=request.get('name')
                    writes=[]
                    if name=='assets.convert':writes=[args.get('artifact_ref',{}).get('id')]
                    if name=='assets.import_native':writes=[args.get('artifact_id')]
                    if name=='scene.materialize':
                        scene=args.get('scene_id','scene.layout');writes=['scene.instance','scene.bindings'] if scene=='scene.layout' else [scene+'.instance',scene+'.bindings']
                    if writes and not set(writes)<=allowed:violation='工具将修改未确认的成果，已停止并返回讨论。'
                    if name in ('build.resume','artisan.resume','build.import'):
                        violation='跨成果检查点需要研究者明确继续，本阶段未执行该操作。'
                if scope is not None and request.get('name') in ('build.start','artisan.start'):
                    generated=([a['id'] for a in request.get('arguments',{}).get('plan',{}).get('assets',[]) if a.get('strategy')=='generate']
                               if request['name']=='build.start' else [request.get('arguments',{}).get('run_id')])
                    if not set(generated)<=set(scope.get('generate_asset_ids',[])):violation='新增资产超出已确认计划，请回到对话讨论。'
            if scope is not None and result.get('status')=='completed':
                changed={a['id'] for a in result.get('output',{}).get('artifacts',[])}
                if not changed<=set(scope.get('artifact_ids',[])):violation='联动修改超出已确认成果范围，候选保留，但没有应用。请讨论新的计划。'
            if violation:
                response={'state':'awaiting_user','job_id':job_id,'reason':violation,'candidate':result,'effects_applied':False}
                atomic_json(marker,response);return response
        if result['status']=='request_tools':
            if self.store.get(job['project_id'])['revision']!=job['revision']:raise Conflict('Stale tool request rejected')
            permitted={t['name']:t['parameters'] for t in job.get('allowed_tools',[])}
            for request in result.get('tool_requests',[]):
                if request.get('name') not in permitted:raise PermissionError('Tool is not authorized by this frozen job: '+str(request.get('name')))
                from jsonschema import validate
                validate(request.get('arguments',{}),permitted[request['name']])
            if self.paths is None: return {'state':'tools_ready','job_id':job_id,'tool_requests':result.get('tool_requests',[])}
            from .tools import default_registry
            registry=default_registry(self.root,self.paths)
            feedback=[]
            for request in result.get('tool_requests',[]):
                if self.store.get(job['project_id'])['revision']!=job['revision']:
                    feedback.append({'job_status':'rejected','error':'A previous tool advanced the project revision. Replan remaining tool requests against the new snapshot.','request':request})
                    continue
                if request['name']=='build.start' and job.get('context',{}).get('build_stop_after'):
                    request=copy.deepcopy(request)
                    request['arguments']['plan']['stop_after']=job['context']['build_stop_after']
                if request['name']=='build.start':
                    from .build_pipeline import validate_reference_coverage
                    try:validate_reference_coverage(request['arguments']['plan'],attachments.get('media',[]))
                    except ValueError as exc:
                        feedback.append({'tool':'build.start','job_status':'rejected','error':str(exc),'request':request})
                        continue
                feedback.append(registry.execute(request,project=job['project_id'],revision=job['revision'],budget_group=job['budget_group']))
            current=self.store.get(job['project_id'])
            building=[f['output'] for f in feedback if f.get('tool')=='build.start' and f.get('job_status')=='completed' and f.get('output',{}).get('build_id')]
            if building:
                response={'state':'waiting_build','job_id':job_id,'build_ids':[b['build_id'] for b in building],
                          'feedback':feedback,'revision':current['revision']}
                atomic_json(marker,response)
                return response
            followup=self.create_job(job['project_id'],current['revision'],job['role'],job['objective'],
                context={**self.continuation(job),'snapshot':current,'tool_feedback':feedback,'attachments':attachments,
                         'queued_roles':job.get('context',{}).get('queued_roles',[]),
                         'build_stop_after':job.get('context',{}).get('build_stop_after'),
                         'build_instructions':job.get('context',{}).get('build_instructions',job.get('context',{}).get('instructions',''))},output_schema=job['output_schema'],driver=driver,
                surface=job.get('surface','business'),
                budget_group=job['budget_group'],idempotency_key=job_id+':feedback')
            response={'state':'tool_feedback','next_jobs':[followup],'feedback':feedback}
            atomic_json(marker,response); return response
        if result['status']!='completed': return {'state':result['status'],'job_id':job_id,'result':result}
        output=result['output']
        if output.get('tool_requests'):
            raise ValueError('Tool execution requires status=request_tools; completed plans cannot conceal tool effects')
        with self.jobs.db() as db:receipt=db.execute('SELECT body FROM applications WHERE job_id=?',(job_id,)).fetchone()
        if not receipt and self.store.get(job['project_id'])['revision'] != job['revision']: raise Conflict('Cannot apply stale model output')
        try:
            if not receipt and job.get('surface')=='research_build' and job.get('context',{}).get('stage_confirmation') and output['artifacts']:
                allowed=set(job.get('context',{}).get('approved_scope',{}).get('artifact_ids',[]))
                derived=set()
                for a in output['artifacts']:
                    if a['type']=='SceneSpec' and a['content'].get('runtime_scene'):
                        ids={'scene.instance','scene.bindings'} if a['id']=='scene.layout' else {a['id']+'.instance',a['id']+'.bindings'}
                        if ids<=allowed:derived|=ids
                model_specs=copy.deepcopy(output['artifacts'])
                if any(a['id'] in derived for a in model_specs):raise ValueError('Native scene outputs are prepared by the tool, not model-authored')
                for a in model_specs:
                    if 'input_ids' in a:a['input_ids']=[x for x in a['input_ids'] if x not in derived]
                preview=self.store.commit(job['project_id'],job['revision'],model_specs,{'kind':'model','job_id':job_id},reason=output['rationale'],dry_run=True)
                tool_outputs=[]
                allowed=set(job.get('context',{}).get('approved_scope',{}).get('artifact_ids',[]))
                from .runtime.scene_build import prepare_scene
                for art in output['artifacts']:
                    if art['type']!='SceneSpec' or not art['content'].get('runtime_scene'):continue
                    derived_ids={'scene.instance','scene.bindings'} if art['id']=='scene.layout' else {art['id']+'.instance',art['id']+'.bindings'}
                    if derived_ids<=allowed:
                        tool_outputs.extend(prepare_scene(self.store,preview,self.paths,art['id']))
                if tool_outputs:
                    output=copy.deepcopy(output);output['artifacts'].extend(tool_outputs)
                    preview=self.store.commit(job['project_id'],job['revision'],output['artifacts'],{'kind':'tool','tool':'candidate.prepare','source_model_job':job_id},reason=output['rationale'],dry_run=True)
                from .runtime.scene_checks import check_candidate_tasks
                checks=check_candidate_tasks(self.store,preview,[a['id'] for a in output['artifacts']],self.paths) if self.paths else {}
                response={'checks':checks,'tool_generated_artifact_ids':[a['id'] for a in tool_outputs],'state':'candidate_review','job_id':job_id,'project':job['project_id'],'base_revision':job['revision'],
                          'artifacts':output['artifacts'],'rationale':output['rationale'],
                          'candidate_refs':[{k:preview['artifacts'][a['id']][k] for k in ('id','type','version','content_hash')} for a in output['artifacts']],
                          'effects_applied':False,'scope':'共同候选已完成引用检查；需研究者采纳，不代表物理任务已通过。'}
                atomic_json(marker,response);return response
            snap=json.loads(receipt[0]) if receipt else self.store.commit(job['project_id'],job['revision'],output['artifacts'],
                 {'kind':'model','driver':result.get('execution',{}).get('driver','unknown'),'execution':result.get('execution',{}),'job_id':job_id,'input_digest':job['input_digest']},
                 reason=output['rationale'],locks=output.get('locks'),unknown_impact=bool(output['unmapped_requirements']) and any(a['type']!='DecisionRecord' for a in output['artifacts']),receipt_id=job_id)
        except (ValueError,KeyError,Conflict) as exc:
            current=self.store.get(job['project_id'])
            if current['revision']!=job['revision']:raise Conflict('Project changed while validating model output') from exc
            diagnostic={'kind':'artifact_commit_rejected','error_type':type(exc).__name__,'error':str(exc),
                'instructions':'Correct the rejected candidate using the actual schema and exact input references. locks contains existing/submitted artifact IDs only, never textual constraints. Keep constraints in artifact content. Nothing from this candidate was committed.',
                'rejected_candidate':output}
            progress=self.jobs.record_progress(job['project_id']+':artifact_validation:'+job['role'],job['revision'],'invalid_candidate',[type(exc).__name__,str(exc)],hashlib.sha256(Path(__file__).read_bytes()).hexdigest())
            if progress.get('paused'):
                response={'state':'validation_blocked','job_id':job_id,'diagnostic':diagnostic,'progress':progress}
            else:
                followup=self.create_job(job['project_id'],current['revision'],job['role'],job['objective'],
                    context={**self.continuation(job),'snapshot':current,'validation_feedback':diagnostic},
                    output_schema=job['output_schema'],driver=driver,surface=job.get('surface','business'),
                    budget_group=job['budget_group'],idempotency_key=job_id+':validation-feedback')
                response={'state':'validation_feedback','job_id':job_id,'next_jobs':[followup],'diagnostic':diagnostic}
            atomic_json(marker,response);return response
        if self.store.get(job['project_id'])['revision']!=snap['revision']:
            return {'state':'applied_then_superseded','revision':snap['revision'],'next_jobs':[]}
        next_jobs=[]
        # Roles commit new revisions. Dispatch sequentially so siblings do not
        # all receive the same snapshot and invalidate one another on commit.
        remaining=[] if job.get('surface')=='research_build' else output['next_jobs']+job.get('context',{}).get('queued_roles',[])
        for i,request in enumerate(remaining[:1]):
            next_jobs.append(self.create_job(job['project_id'],snap['revision'],request['role'],request['objective'],
             context={**self.continuation(job),'snapshot':snap,'unmapped_requirements':output['unmapped_requirements'],'attachments':attachments,
                      'queued_roles':remaining[1:],'build_instructions':job.get('context',{}).get('build_instructions',job.get('context',{}).get('instructions',''))},driver=driver,
             surface=job.get('surface','business'),
             output_schema=PLAN_SCHEMA,budget_group=job['budget_group'],idempotency_key=f'{job_id}:next:{i}'))
        response={'state':'applied','revision':snap['revision'],'next_jobs':next_jobs,
                  'tool_requests':output.get('tool_requests',[]),'unmapped_requirements':output['unmapped_requirements']}
        atomic_json(marker,response)
        return response

    def adopt_candidate(self,job_id,project):
        marker=self.root/'applied'/f'{job_id}.json';record=json.loads(marker.read_text())
        job=self.jobs.get(job_id)
        if job['project_id']!=project:raise Conflict('候选属于另一工程')
        if record.get('adopted'):return record
        if record.get('state')!='candidate_review':raise Conflict('没有待采纳的共同候选')
        snap=self.store.commit(project,record['base_revision'],record['artifacts'],
            {'kind':'tool' if record.get('tool_generated_artifact_ids') else 'model','tool':'candidate.adopt','job_id':job_id,'execution':job['result'].get('execution',{}),'approved_by':'researcher'},
            reason=record['rationale'],receipt_id=job_id)
        record.update(state='applied',adopted=True,revision=snap['revision'],effects_applied=True,next_jobs=[])
        atomic_json(marker,record);return record

    def advance_builds(self,authorized_projects):
        """Advance persisted native runs without spending model calls on polling.

        Only explicitly confirmed project groups are eligible. Native provider
        jobs remain available to the model worker while generation is waiting.
        """
        from .build_pipeline import BuildPipeline
        from .tools import default_registry
        service=BuildPipeline(self.root,self.paths or {})
        changes=[]
        # A separate, confirmed scene edit may supersede the model continuation
        # while its already-approved native asset build remains valid. Continue
        # observing that build, preserving its own stop point and input checks.
        # This never retries a stopped native process or creates a model job.
        holds_path=self.root/'worker_holds.json'
        holds=json.loads(holds_path.read_text()).get('projects',{}) if holds_path.exists() else {}
        for path in (self.root/'builds').glob('*/build.json'):
            build=json.loads(path.read_text())
            if build['project'] not in authorized_projects or build['state'] not in {'assets_pending','scene_pending','blocked'}:continue
            if build['state']=='blocked' and not any(s.get('native_run_id') for s in [*build['assets'].values(),build.get('scene',{})]):continue
            if any('artisan:'+build['project']+':'+str(s.get('native_run_id','')) in holds for s in build['assets'].values()):continue
            current=self.store.get(build['project'])
            context={'project':build['project'],'revision':current['revision'],'budget_group':build['budget_group'],'workspace':str(self.root.resolve())}
            try:service.advance({'build_id':build['build_id']},context)
            except Conflict:pass # Changed source requires a new plan; never rebind it.
        for marker in (self.root/'applied').glob('*.json'):
            record=json.loads(marker.read_text())
            if record.get('state')!='waiting_build':continue
            job=self.jobs.get(record['job_id'])
            if job['project_id'] not in authorized_projects:continue
            context={'project':job['project_id'],'revision':job['revision'],
                     'budget_group':job['budget_group'],'workspace':str(self.root.resolve())}
            results=[];waiting=False;paused=False
            for bid in record['build_ids']:
                try:
                    out=service.advance({'build_id':bid},context)
                    if out['state'] in {'assets_pending','scene_pending'} or out.get('pending_jobs'):waiting=True
                    if out['state']=='awaiting_user':paused=True
                    if out['state']=='ready_to_import':
                        registry=default_registry(self.root,self.paths or {})
                        result=registry.execute({'id':job['job_id']+':import:'+bid,'name':'build.import','arguments':{'build_id':bid}},
                            project=job['project_id'],revision=context['revision'],budget_group=job['budget_group'])
                        results.append(result)
                    else:results.append({'tool':'build.advance','job_status':'completed','output':out})
                except Exception as exc:results.append({'tool':'build.advance','job_status':'failed','error':str(exc)})
            if any(r.get('output',{}).get('superseded_by') for r in results):
                record.update(state='build_superseded',results=results);atomic_json(marker,record);changes.append(record);continue
            if waiting:continue
            if paused:
                record.update(state='awaiting_user',results=results)
                atomic_json(marker,record);changes.append(record);continue
            current=self.store.get(job['project_id'])
            # A concurrent user edit is not permission to apply a stale plan.
            imported=any(r.get('tool')=='build.import' and r.get('job_status')=='completed' for r in results)
            if current['revision']!=context['revision'] and not imported:
                record.update(state='build_superseded',results=results)
                atomic_json(marker,record);changes.append(record);continue
            followup=self.create_job(job['project_id'],current['revision'],job['role'],job['objective'],
                context={**self.continuation(job),'snapshot':current,
                         'tool_feedback':results,
                         'attachments':job.get('context',{}).get('attachments',{}),
                         'queued_roles':job.get('context',{}).get('queued_roles',[]),
                         'build_stop_after':job.get('context',{}).get('build_stop_after'),
                         'build_instructions':job.get('context',{}).get('build_instructions',job.get('context',{}).get('instructions',''))},
                output_schema=job['output_schema'],driver=job['driver'],surface=job.get('surface','business'),
                budget_group=job['budget_group'],idempotency_key=job['job_id']+':build-ready:'+digest(results))
            record.update(state='tool_feedback',results=results,next_jobs=[followup])
            atomic_json(marker,record);changes.append(record)
        return changes
