import base64
import json
import pytest
from autobench.conversation import Conversation
from autobench.jobs import Conflict

PNG=base64.b64decode('iVBORw0KGgoAAAANSUhEUgAAAAEAAAABCAQAAAC1HAwCAAAAC0lEQVR42mP8/x8AAwMCAO+aVn0AAAAASUVORK5CYII=')

def answer(service,job_id,text='先确定你想比较的能力。',proposal=None):
    job=service.jobs.claim(job_id)
    result={'job_id':job_id,'input_digest':job['input_digest'],'status':'completed',
            'output':{'assistant_message':text,'suggestions':['比较规划能力'],'proposal':proposal},
            'execution':{'driver':'test_fixture','paid_api_calls':0}}
    service.jobs.submit(job_id,result,job['lease_token'])
    return result

def test_real_reply_required_and_same_send_id_idempotent(tmp_path):
    c=Conversation(tmp_path);p=c.create_project('桌面研究')['id']
    x=c.send(p,'我还没想清楚想测什么','one')
    assert x['status']['state']=='waiting_model' and not x['worker']['online']
    assert [m['role'] for m in x['messages']]==['user']
    assert c.send(p,'我还没想清楚想测什么','one')['pending_job_ids']==x['pending_job_ids']
    with pytest.raises(Conflict):c.send(p,'不同消息','one')
    with pytest.raises(Conflict):c.send(p,'并发第二条','two')
    answer(c,x['pending_job_ids'][0])
    y=c.view(p);assert y['messages'][-1]['role']=='assistant'
    assert y['status']['state']=='awaiting_user'
    assert c.store.get(p)['revision']==0
    assert not (tmp_path/'releases').exists()
    assert len(c.view(p)['messages'])==2
    assert c.coord.apply(x['pending_job_ids'][0])['state']=='conversation_only'
    assert c.store.get(p)['revision']==0

def test_multiturn_and_images_frozen_into_next_job(tmp_path):
    c=Conversation(tmp_path);p=c.create_project('参考图片')['id']
    image={'name':'真实参考.png','data_url':'data:image/png;base64,'+base64.b64encode(PNG).decode()}
    x=c.send(p,'看看这个','one',[image]);j=c.jobs.get(x['pending_job_ids'][0])
    assert len(j['media'])==1 and 'data:image' not in json.dumps(j)
    assert j['context']['attachments']['media'][0]['sha256']==j['media'][0]['sha256']
    answer(c,j['job_id'],'我会把这张图片作为外观参考，不宣称它已可交互。')
    y=c.send(p,'沿用刚才的图片，先聊任务','two')
    next_job=c.jobs.get(y['pending_job_ids'][0])
    assert next_job['media']==j['media']
    assert [m['role'] for m in next_job['context']['conversation']]==['user','assistant']
    assert '外观参考' in next_job['context']['conversation'][-1]['text']

def test_proposal_confirm_guard_and_unknown_task_not_downgraded(tmp_path):
    c=Conversation(tmp_path);p=c.create_project('长程任务')['id']
    x=c.send(p,'开柜取物再整理桌面','one')
    proposal={k:'待讨论' for k in ['title','goal','robot','task','scene','score']}
    proposal.update(task_family='long_horizon_rearrange',open_questions=[],limitations=['需要新的任务适配'])
    answer(c,x['pending_job_ids'][0],proposal=proposal)
    v=c.view(p);assert v['proposal']['can_build']
    assert not v['proposal']['runtime_supported']
    assert v['proposal']['task_family']=='long_horizon_rearrange'
    assert v['proposal']['limitations']==['需要新的任务适配']
    assert c.store.get(p)['revision']==0
    proposal['task_family']='bound_cabinet_close'
    y=c.send(p,'另聊一个关门任务','two');answer(c,y['pending_job_ids'][0],proposal=proposal)
    v=c.view(p);assert v['proposal']['can_build']
    with pytest.raises(Conflict):c.send(p,'确认旧方案','old',intent='build',proposal_id=x['pending_job_ids'][0])
    c.store.commit(p,0,[],{'kind':'user'},reason='changed')
    with pytest.raises(Conflict):c.send(p,'确认过期方案','stale',intent='build',proposal_id=v['proposal']['id'])

def test_only_researcher_questions_block_preparation(tmp_path):
    c=Conversation(tmp_path);p=c.create_project('研究者决定')['id']
    x=c.send(p,'机器人由我决定，其余由你选择','one')
    proposal={k:'尚需机器人选择' for k in ['title','goal','robot','task','scene','score']}
    proposal.update(task_family='multi_stage',open_questions=['选择哪个机器人？'],limitations=['运行能力待实现'])
    answer(c,x['pending_job_ids'][0],proposal=proposal)
    v=c.view(p);assert not v['proposal']['can_build']
    with pytest.raises(ValueError,match='决定'):c.send(p,'确认','build',intent='build',proposal_id=v['proposal']['id'])

def test_confirmed_build_uses_business_coordinator_not_fake_assets(tmp_path):
    c=Conversation(tmp_path);p=c.create_project('关门')['id'];x=c.send(p,'关门','one')
    proposal={k:'关门' for k in ['title','goal','robot','task','scene','score']}
    proposal.update(task_family='bound_cabinet_close',open_questions=[],limitations=[])
    answer(c,x['pending_job_ids'][0],proposal=proposal);prop=c.view(p)['proposal']
    y=c.send(p,'确认并构建','build',intent='build',proposal_id=prop['id'])
    j=c.jobs.get(y['pending_job_ids'][0]);assert j['surface']=='research_build'
    assert 'artifacts' in j['output_schema']['required']
    assert c.store.get(p)['artifacts']=={}
    with c.jobs.db() as db:assert db.execute('SELECT proposal_id FROM chat_builds WHERE project=?',(p,)).fetchone()[0]==prop['id']

def test_isolation_and_invalid_upload_does_not_enqueue(tmp_path):
    c=Conversation(tmp_path);p=c.create_project('一')['id'];q=c.create_project('二')['id']
    with pytest.raises(ValueError):c.send(p,'图','bad',[{'data_url':'data:image/png;base64,YmFk'}])
    assert c.jobs.list()==[]
    c.send(p,'只属于一','one')
    assert c.view(q)['messages']==[] and not c.view(q)['pending_job_ids']

def test_legacy_requests_and_replies_visible_without_reexecution(tmp_path):
    c=Conversation(tmp_path);j=c.coord.request('old','之前的模糊要求')
    assert c.view('old')['messages'][0]['text']=='之前的模糊要求'
    claim=c.jobs.claim(j['job_id']);c.jobs.submit(j['job_id'],{'job_id':j['job_id'],'input_digest':j['input_digest'],
      'status':'need_user_decision','assistant_message':'请明确研究目标。'},claim['lease_token'])
    assert c.view('old')['messages'][-1]['text']=='请明确研究目标。'
    assert c.store.get('old')['revision']==0

def test_business_tool_request_with_null_output_does_not_break_chat(tmp_path):
    c=Conversation(tmp_path);j=c.coord.request('p','准备检索')
    claim=c.jobs.claim(j['job_id']);c.jobs.submit(j['job_id'],{'job_id':j['job_id'],'input_digest':j['input_digest'],
       'status':'request_tools','output':None,'tool_requests':[{'id':'one','name':'resources.search','arguments':{}}]},claim['lease_token'])
    assert c.view('p')['project']['id']=='p'


def test_trial_summary_is_readonly_and_preserves_confirmed_proposal(tmp_path):
    c=Conversation(tmp_path);p=c.create_project('trial')['id']
    x=c.send(p,'close door','first')
    proposal={k:'native close' for k in ['title','goal','robot','task','scene','score']}
    proposal.update(task_family='bound_cabinet_close',open_questions=[],limitations=[])
    answer(c,x['pending_job_ids'][0],proposal=proposal);old=c.view(p)['proposal']
    j=c.summarize_run(p,'trial-one',{'job_status':'completed','output':{'task_success':True}})
    assert j['allowed_tools']==[] and j['context']['run_summary']
    answer(c,j['job_id'],'参考通过；不代表通用任务成功。')
    view=c.view(p);assert view['proposal']['id']==old['id']
    assert view['messages'][-1]['text'].startswith('参考通过')
    assert c.store.get(p)['revision']==0


def test_console_run_is_visible_until_actual_report_replaces_start_record(tmp_path):
    import os
    from autobench.jobs import atomic_json
    c=Conversation(tmp_path);p=c.create_project('trial')['id'];path=tmp_path/'console_runs'/'fixture.json'
    atomic_json(path,{'state':'running','project':p,'owner_pid':os.getpid()})
    assert c.view(p)['status']['state']=='building'
    atomic_json(path,{'job_status':'completed','project':p})
    assert c.view(p)['status']['state']=='idle'


def test_selected_visual_reaches_model_and_does_not_repeat_in_unrelated_turn(tmp_path,monkeypatch):
    c=Conversation(tmp_path);p=c.create_project('按需图片')['id']
    inspected={'artifact_id':'asset','artifact_version':1,'content_hash':'correct','asset_id':'fixture','joints':[],
               'scope':'geometry only','source_hashes':{'mesh':'abc'},'artifact_content':{'description':'selected cabinet'}}
    monkeypatch.setattr('autobench.inspection.inspect_asset',lambda *args:inspected)
    image={'name':'审阅视图','data_url':'data:image/png;base64,'+base64.b64encode(PNG).decode(),
           'inspection':{'artifact_id':'asset','content_hash':'correct','source_hashes':{'mesh':'abc'}}}
    result=c.send(p,'只检查形状','visual',[image]);job=c.jobs.get(result['pending_job_ids'][0])
    assert job['media'] and job['context']['selected_artifact_inspection'][0]['content_hash']=='correct'
    answer(c,job['job_id'],'形状已看到；物理未检查。')
    next_job=c.jobs.get(c.send(p,'另一个概念问题','later')['pending_job_ids'][0])
    assert next_job['media']==[]
    answer(c,next_job['job_id'])
    image['inspection']['content_hash']='old'
    with pytest.raises(Conflict,match='过期'):c.send(p,'过期视图','stale-visual',[image])


def test_historical_visual_revision_reaches_resolver_and_model(tmp_path,monkeypatch):
    c=Conversation(tmp_path);p=c.create_project('历史视图')['id'];calls=[]
    def inspect(store,project,artifact,revision):
        calls.append((project,artifact,revision))
        return {'artifact_id':'asset','artifact_version':1,'project_revision':2,'content_hash':'old',
                'asset_id':'fixture','joints':[],'scope':'historical geometry','source_hashes':{'mesh':'abc'},'artifact_content':{'old':True}}
    monkeypatch.setattr('autobench.inspection.inspect_asset',inspect)
    image={'name':'历史视图','data_url':'data:image/png;base64,'+base64.b64encode(PNG).decode(),
           'inspection':{'artifact_id':'asset','project_revision':2,'content_hash':'old','source_hashes':{'mesh':'abc'},'view_scope':'selected_instance_isolated'}}
    result=c.send(p,'以这个历史版本讨论','history-view',[image]);job=c.jobs.get(result['pending_job_ids'][0])
    assert calls==[(p,'asset',2)]
    selected=job['context']['selected_artifact_inspection'][0]
    assert selected['project_revision']==2 and selected['artifact_content']=={'old':True}
    assert selected['browser_view_scope']=='selected_instance_isolated'
