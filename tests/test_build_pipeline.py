"""Pipeline state/transaction tests with explicitly synthetic native-tool fixtures.

These do not claim native generation, rendering or physical task acceptance.
"""
import copy
import json
from pathlib import Path
import pytest
from autobench.build_pipeline import BuildPipeline,file_hash,search_resources
from autobench.jobs import atomic_json,Conflict


class AssetFixture:
    def __init__(self,case):self.case=case;self.starts=0;self.ready=False
    def start(self,args,context):self.starts+=1;return self.status(args,context)
    def status(self,args,context):
        return {'status':'accepted_asset' if self.ready else 'running','supervisor_alive':not self.ready,
                'case':str(self.case),'pending_jobs':[] if self.ready else [{'job_id':'fixture-asset-job','state':'pending'}]}


class SceneFixture:
    def __init__(self,out):self.out=out;self.starts=0;self.ready=False
    def start(self,args,context):
        self.starts+=1;self.context=context;return self.status(args,context)
    def status(self,args,context):
        return {'run_id':'f'*64,'state':'completed' if self.ready else 'waiting_for_model',
                'alive':not self.ready,'output_directory':str(self.out),
                'model_job':{'job_id':'fixture-scene-job','state':'completed' if self.ready else 'pending'}}


@pytest.fixture
def pipeline(tmp_path):
    service=BuildPipeline(tmp_path/'workspace',{})
    service.store.create('project','Synthetic orchestration test')
    case=tmp_path/'native_fixture';exports=case/'exports';exports.mkdir(parents=True)
    (case/'model.py').write_text('# synthetic native result fixture\n')
    urdf=exports/'object.urdf';urdf.write_text('<robot name="fixture"><link name="body"/><link name="door"/><joint name="hinge" type="revolute"><parent link="body"/><child link="door"/><axis xyz="0 0 1"/><limit lower="0" upper="1" effort="1" velocity="1"/></joint></robot>')
    manifest=exports/'export_manifest.json';atomic_json(manifest,{'status':'accepted','candidate_id':'fixture-candidate'})
    atomic_json(case/'acceptance.json',{'status':'accepted_asset','candidate_id':'fixture-candidate','model_sha256':file_hash(case/'model.py'),
        'export':{'manifest':str(manifest),'exports':{'urdf':str(urdf)}}})
    atomic_json(case/'blueprint.json',{'test_fixture':True})
    out=tmp_path/'scene_fixture';normalized=out/'normalized';normalized.mkdir(parents=True)
    atomic_json(out/'completed.json',{'fixture_only':True});atomic_json(out/'house_layout.json',{'fixture_only':True})
    atomic_json(normalized/'SceneSpec.json',{'rooms':[{'semantic_id':'room:fixture'}],'source_sha256':file_hash(out/'house_layout.json')})
    atomic_json(normalized/'SceneInstance.json',{'elements':[{'semantic_id':'fixture:floor','kind':'static_box'}]})
    atomic_json(normalized/'BindingMap.json',{'fixture:floor':'/World/Floor'})
    (normalized/'room.usda').write_text('#usda 1.0\n(defaultPrim="World")\ndef Xform "World" {}\n')
    atomic_json(normalized/'normalization_complete.json',{'scene_instance_sha256':file_hash(normalized/'SceneInstance.json'),'room_usd_sha256':file_hash(normalized/'room.usda')})
    service.artisan=AssetFixture(case);service.scenesmith=SceneFixture(out)
    return service


def context(service):return {'project':'project','revision':service.store.get('project')['revision'],'budget_group':'project','workspace':str(service.workspace)}


def plan():
    return {'requirements':{'raw_request':'explicit synthetic test requirements'},
            'assets':[{'id':'cabinet','strategy':'generate','request':'Create the cabinet according to the explicit test requirements.','resource_query':{'joint_types':['revolute']}}],
            'scene':{'strategy':'generate','prompt':'Create a room matching the explicit test requirements without fabricating physics evidence.'}}


def finish(service,p):
    state=service.start({'plan':p},context(service));args={'build_id':state['build_id']}
    service.artisan.ready=True;service.advance(args,context(service))
    service.scenesmith.ready=True;state=service.advance(args,context(service))
    assert state['state']=='ready_to_import'
    return args,service.import_outputs(args,context(service))


def test_async_advance_does_not_answer_jobs_or_restart_native_tools(pipeline):
    p=plan();first=pipeline.start({'plan':p},context(pipeline));args={'build_id':first['build_id']}
    again=pipeline.start({'plan':p},context(pipeline))
    for _ in range(4):pipeline.advance(args,context(pipeline))
    assert again['build_id']==first['build_id'] and pipeline.artisan.starts==1 and pipeline.scenesmith.starts==0
    assert first['pending_jobs'][0]['job_id']=='fixture-asset-job'
    pipeline.artisan.ready=True;pipeline.advance(args,context(pipeline))
    assert pipeline.scenesmith.starts==1
    assert pipeline.scenesmith.context['project']!='project'
    assert pipeline.scenesmith.context['budget_group']=='project'
    for _ in range(3):pipeline.advance(args,context(pipeline))
    assert pipeline.scenesmith.starts==1


def test_terminal_native_model_failure_blocks_before_process_exit(pipeline,monkeypatch):
    native=pipeline.artisan.status({},context(pipeline))
    native.update(terminal_model_failure=True,pending_jobs=[],status='blocked_model_decision')
    monkeypatch.setattr(pipeline.artisan,'status',lambda args,ctx:native)
    result=pipeline.start({'plan':plan()},context(pipeline))
    assert result['state']=='blocked' and result['assets']['cabinet']['state']=='blocked'


def test_reference_media_hashes_are_frozen_and_forwarded_to_native_provider(pipeline,monkeypatch):
    calls=[];start=pipeline.artisan.start
    def capture(args,ctx):calls.append(args);return start(args,ctx)
    monkeypatch.setattr(pipeline.artisan,'start',capture)
    requested=plan();requested['assets'][0]['reference_media']=[{'sha256':'a'*64}]
    state=pipeline.start({'plan':requested},context(pipeline))
    assert calls[0]['reference_media']==[{'sha256':'a'*64}]
    frozen=json.loads((pipeline._directory(state['build_id'])/'build.json').read_text())
    assert frozen['plan']['assets'][0]['reference_media']==calls[0]['reference_media']


def test_static_validation_selection_is_frozen_and_forwarded(pipeline,monkeypatch):
    calls=[];start=pipeline.artisan.start
    def capture(args,ctx):calls.append(args);return start(args,ctx)
    monkeypatch.setattr(pipeline.artisan,'start',capture)
    requested=plan();requested['assets'][0]['validation_contract']='static-rigid.v1'
    state=pipeline.start({'plan':requested},context(pipeline))
    assert calls[0]['validation_contract']=='static-rigid.v1'
    frozen=json.loads((pipeline._directory(state['build_id'])/'build.json').read_text())
    assert frozen['plan']['assets'][0]['validation_contract']=='static-rigid.v1'


def test_pause_waits_for_assets_without_mutating_plan_or_stopping_native(pipeline):
    requested=plan();state=pipeline.start({'plan':requested},context(pipeline));args={'build_id':state['build_id']}
    paused=pipeline.pause(args,context(pipeline))
    assert paused['state']=='assets_pending' and paused['pause_request']['effective_checkpoint']=='assets'
    assert pipeline.artisan.starts==1 and pipeline.scenesmith.starts==0
    pipeline.artisan.ready=True
    arrived=pipeline.advance(args,context(pipeline))
    assert arrived['state']=='awaiting_user' and arrived['waiting_after']=='assets' and pipeline.scenesmith.starts==0
    for _ in range(2):assert pipeline.advance(args,context(pipeline))['state']=='awaiting_user'
    with pytest.raises(Conflict,match='not all ready'):pipeline.import_outputs(args,context(pipeline))
    resumed=pipeline.advance({**args,'resume':True},context(pipeline))
    assert resumed['state']=='scene_pending' and resumed['pause_request'] is None
    record=json.loads((pipeline._directory(state['build_id'])/'build.json').read_text())
    assert record['plan']==requested
    assert [e['kind'] for e in record['events']]==['build_pause_requested','build_pause_acknowledged']


def test_pause_after_scene_start_moves_to_next_safe_checkpoint(pipeline):
    state=pipeline.start({'plan':plan()},context(pipeline));args={'build_id':state['build_id']}
    pipeline.artisan.ready=True;pipeline.advance(args,context(pipeline))
    pause=pipeline.pause({**args,'after':'assets'},context(pipeline))
    assert pause['pause_request']['requested_checkpoint']=='assets'
    assert pause['pause_request']['effective_checkpoint']=='scene' and pause['state']=='scene_pending'
    pipeline.scenesmith.ready=True
    arrived=pipeline.advance(args,context(pipeline));assert arrived['state']=='awaiting_user' and arrived['waiting_after']=='scene'
    assert pipeline.advance({**args,'resume':True},context(pipeline))['state']=='ready_to_import'


def test_resume_cancels_pending_pause_without_restarting_live_work(pipeline):
    state=pipeline.start({'plan':plan()},context(pipeline));args={'build_id':state['build_id']}
    pipeline.pause({**args,'after':'scene'},context(pipeline))
    resumed=pipeline.advance({**args,'resume':True},context(pipeline))
    assert resumed['pause_request'] is None and resumed['state']=='assets_pending' and pipeline.artisan.starts==1


def test_independent_running_asset_keeps_build_pending_despite_other_blocked_asset(pipeline,monkeypatch):
    original=pipeline.artisan.status
    def status(args,ctx):
        out=original(args,ctx)
        if args['run_id'].endswith('_cabinet'):out.update(supervisor_alive=False,pending_jobs=[])
        else:out.update(supervisor_alive=True,pending_jobs=[])
        return out
    monkeypatch.setattr(pipeline.artisan,'status',status)
    requested=plan();requested['assets'].append({**requested['assets'][0],'id':'independent'})
    state=pipeline.start({'plan':requested},context(pipeline))
    assert state['assets']['cabinet']['state']=='blocked' and state['assets']['independent']['state']=='running'
    assert state['pending_jobs']==[] and state['state']=='assets_pending'


def test_asset_start_exception_does_not_block_other_work_or_auto_retry(pipeline,monkeypatch):
    original=pipeline.artisan.start;failed=[]
    def start(args,ctx):
        if args['run_id'].endswith('_cabinet'):
            failed.append(args['run_id']);raise RuntimeError('fixture failed candidate validation')
        return original(args,ctx)
    monkeypatch.setattr(pipeline.artisan,'start',start)
    requested=plan();requested['assets'].append({**requested['assets'][0],'id':'independent'})
    state=pipeline.start({'plan':requested},context(pipeline));args={'build_id':state['build_id']}
    assert state['state']=='assets_pending' and state['assets']['cabinet']['last_error']['type']=='RuntimeError'
    assert pipeline.artisan.starts==1
    pipeline.advance(args,context(pipeline));assert len(failed)==1


def test_import_commits_real_artifact_envelopes_once_without_physics_claim(pipeline):
    args,result=finish(pipeline,plan());snapshot=pipeline.store.get('project')
    assert result['state']=='imported' and result['project_revision']==1
    assert {'asset.cabinet','blueprint.cabinet','scene','scene.instance','scene.bindings'}<=set(snapshot['artifacts'])
    assert all(a['producer']['kind']=='tool' for a in snapshot['artifacts'].values())
    assert not any(a['type']=='CheckReport' for a in snapshot['artifacts'].values())
    repeated=pipeline.import_outputs(args,context(pipeline));assert repeated['project_revision']==1
    assert pipeline.store.get('project')['revision']==1


def test_scene_edit_reuses_imported_asset_hash_and_version(pipeline):
    finish(pipeline,plan());before=pipeline.store.get('project')['artifacts']['asset.cabinet']
    p=plan();p['assets'][0].update(strategy='reuse',artifact_id='asset.cabinet')
    p['scene']['prompt']='Create a different room layout from the new explicit request, preserving the selected source asset.'
    pipeline.scenesmith.ready=False
    state=pipeline.start({'plan':p},context(pipeline));assert state['state']=='scene_pending'
    assert pipeline.artisan.starts==1
    pipeline.scenesmith.ready=True;args={'build_id':state['build_id']};pipeline.advance(args,context(pipeline))
    pipeline.import_outputs(args,context(pipeline));after=pipeline.store.get('project')['artifacts']['asset.cabinet']
    assert (before['content_hash'],before['version'])==(after['content_hash'],after['version'])
    found=search_resources(pipeline.workspace,{}, {'joint_types':['revolute']})
    assert any(row['id']=='project:project:asset.cabinet' for row in found['matches'])


def test_user_asset_checkpoint_blocks_scene_until_explicit_resume(pipeline):
    p=plan();p['stop_after']='assets';pipeline.artisan.ready=True
    state=pipeline.start({'plan':p},context(pipeline));args={'build_id':state['build_id']}
    assert state['state']=='awaiting_user' and pipeline.scenesmith.starts==0
    assert pipeline.advance(args,context(pipeline))['state']=='awaiting_user'
    with pytest.raises(Conflict,match='not all ready'):pipeline.import_outputs(args,context(pipeline))
    pipeline.advance({**args,'resume':True},context(pipeline));assert pipeline.scenesmith.starts==1


def test_changed_native_source_before_import_is_rejected(pipeline):
    pipeline.artisan.ready=True;pipeline.scenesmith.ready=True
    state=pipeline.start({'plan':plan()},context(pipeline));assert state['state']=='ready_to_import'
    (pipeline.artisan.case/'exports/object.urdf').write_text('changed')
    with pytest.raises(Conflict,match='source changed'):pipeline.import_outputs({'build_id':state['build_id']},context(pipeline))
    assert pipeline.store.get('project')['revision']==0


def test_search_only_is_terminal_selection_request_not_silent_generation(pipeline):
    p=plan();p['assets'][0]['strategy']='search'
    state=pipeline.start({'plan':p},context(pipeline))
    assert state['state']=='selection_required' and pipeline.artisan.starts==0 and pipeline.scenesmith.starts==0


def test_commit_receipt_recovers_crash_before_build_marker(pipeline,monkeypatch):
    pipeline.artisan.ready=True;pipeline.scenesmith.ready=True
    state=pipeline.start({'plan':plan()},context(pipeline));args={'build_id':state['build_id']}
    import autobench.build_pipeline as module
    original=module.atomic_json
    def crash(path,body):
        if Path(path).name=='build.json' and body.get('import_receipt_id'):raise RuntimeError('test crash after SQL commit')
        return original(path,body)
    monkeypatch.setattr(module,'atomic_json',crash)
    with pytest.raises(RuntimeError,match='after SQL'):pipeline.import_outputs(args,context(pipeline))
    assert pipeline.store.get('project')['revision']==1
    monkeypatch.setattr(module,'atomic_json',original)
    result=pipeline.import_outputs(args,context(pipeline));assert result['project_revision']==1


def test_ready_asset_at_user_checkpoint_is_reusable_in_a_new_plan(pipeline):
    p=plan();p['stop_after']='assets';pipeline.artisan.ready=True
    first=pipeline.start({'plan':p},context(pipeline));assert first['state']=='awaiting_user'
    new=plan();new['assets'][0].update(strategy='reuse',resource_id=f"build:{first['build_id']}:cabinet")
    second=pipeline.start({'plan':new},context(pipeline))
    assert second['state']=='scene_pending' and pipeline.artisan.starts==1 and pipeline.scenesmith.starts==1


def test_dead_supervisor_with_pending_job_is_blocked_not_infinite_poll(pipeline,monkeypatch):
    state=pipeline.start({'plan':plan()},context(pipeline));args={'build_id':state['build_id']}
    old=pipeline.artisan.status
    monkeypatch.setattr(pipeline.artisan,'status',lambda *args:old(*args)|{'supervisor_alive':False})
    assert pipeline.advance(args,context(pipeline))['state']=='blocked'


def test_reused_source_mutation_between_ready_and_import_is_rejected(pipeline):
    finish(pipeline,plan())
    p=plan();p['assets'][0].update(strategy='reuse',artifact_id='asset.cabinet')
    state=pipeline.start({'plan':p},context(pipeline));assert state['state']=='ready_to_import'
    (pipeline.artisan.case/'exports/object.urdf').write_text('changed after reuse preparation')
    with pytest.raises(Conflict,match='Reused asset source changed'):
        pipeline.import_outputs({'build_id':state['build_id']},context(pipeline))


def test_scene_reuse_across_projects_has_real_hash_and_local_dependencies(pipeline):
    _,imported=finish(pipeline,plan())
    rows=pipeline.scene_resources({})['matches'];assert len(rows)==1
    selected=rows[0];assert selected['project']=='project'
    pipeline.store.create('consumer','reuse scene')
    ctx={'project':'consumer','revision':0,'budget_group':'consumer','workspace':str(pipeline.workspace)}
    p={'requirements':{},'assets':[],'scene':{'strategy':'reuse','resource_id':selected['id']}}
    result=pipeline.start({'plan':p},ctx);assert result['state']=='ready_to_import'
    pipeline.import_outputs({'build_id':result['build_id']},ctx)
    content=pipeline.store.get('consumer')['artifacts']['scene.instance']
    assert content['inputs'][0]['id'].startswith('build.resources.')
    source=Path(selected['runtime_scene']['room_usd']);source.write_text('tampered')
    assert not pipeline.scene_resources({})['matches']


def test_new_confirmed_plan_retires_old_pause_without_erasing_outputs(pipeline):
    p=plan();p['stop_after']='assets';pipeline.artisan.ready=True
    first=pipeline.start({'plan':p},context(pipeline));assert first['state']=='awaiting_user'
    changed=copy.deepcopy(p);changed['requirements']['change']='Alter task only, keep asset'
    pipeline.store.commit('project',0,[{'id':'intent','type':'IntentSpec','content':{'change':'Confirmed changed plan'}}],{'kind':'user'})
    second=pipeline.start({'plan':changed},context(pipeline));assert second['build_id']!=first['build_id']
    old=pipeline.status({'build_id':first['build_id']},context(pipeline))
    assert old['state']=='superseded' and old['superseded_by']==second['build_id']
    assert old['assets']['cabinet']['state']=='ready'
    with pytest.raises(Conflict,match='superseded'):pipeline.advance({'build_id':first['build_id'],'resume':True},context(pipeline))
    with pytest.raises(Conflict,match='Superseded'):pipeline.import_outputs({'build_id':first['build_id']},context(pipeline))


def test_failed_same_revision_cannot_spawn_changed_duplicate(pipeline):
    first=pipeline.start({'plan':plan()},context(pipeline))
    changed=plan();changed['assets'][0]['request']+=' Try again with different wording.'
    with pytest.raises(Conflict,match='Inspect/resume'):
        pipeline.start({'plan':changed},context(pipeline))
    assert pipeline.artisan.starts==1
    assert pipeline.start({'plan':plan()},context(pipeline))['build_id']==first['build_id']


def test_reviewed_assets_can_resume_to_scene_checkpoint_without_rewriting_plan(pipeline):
    requested=plan();requested['stop_after']='assets'
    started=pipeline.start({'plan':requested},context(pipeline));args={'build_id':started['build_id']}
    pipeline.artisan.ready=True
    assert pipeline.advance(args,context(pipeline))['state']=='awaiting_user'
    with pytest.raises(Conflict,match='检查点'):
        pipeline.advance({**args,'resume':True,'next_stop_after':'assets'},context(pipeline))
    pipeline.advance({**args,'resume':True,'next_stop_after':'scene'},context(pipeline))
    pipeline.scenesmith.ready=True
    state=pipeline.advance(args,context(pipeline))
    assert state['state']=='awaiting_user' and state['waiting_after']=='scene'
    record=json.loads((pipeline._directory(state['build_id'])/'build.json').read_text())
    assert record['plan']==requested and record['execution_stop_after']=='scene'
    assert pipeline.advance({**args,'resume':True,'next_stop_after':None},context(pipeline))['state']=='ready_to_import'


def test_new_build_follows_explicit_inputs_not_unrelated_task(pipeline):
    pipeline.store.commit('project',0,[{'id':'task.other','type':'TaskSpec','content':{'instruction':'unrelated task'}},
        {'id':'room','type':'SceneInstance','content':{'note':'source selection fixture'}}],{'kind':'user'})
    p=plan();p['scene']={'strategy':'reuse','artifact_id':'room'}
    started=pipeline.start({'plan':p},context(pipeline));args={'build_id':started['build_id']}
    pipeline.store.commit('project',1,[{'id':'task.other','type':'TaskSpec','content':{'instruction':'changed unrelated task'}}],{'kind':'user'})
    assert pipeline.advance(args,context(pipeline))['state']=='assets_pending'
    assert pipeline.artisan.starts==1
    pipeline.store.commit('project',2,[{'id':'room','type':'SceneInstance','content':{'note':'changed selected source'}}],{'kind':'user'})
    with pytest.raises(Conflict,match='Build input changed'):pipeline.advance(args,context(pipeline))
