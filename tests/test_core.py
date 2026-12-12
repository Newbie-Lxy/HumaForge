import json,time
import pytest
from autobench.jobs import JobStore,Conflict,BudgetExceeded
from autobench.store import ProjectStore

def answer(j): return {'job_id':j['job_id'],'input_digest':j['input_digest'],'status':'completed','output':{'value':3}}

def test_recovery_idempotency_and_lease(tmp_path):
    s=JobStore(tmp_path);j=s.create('p',0,'intent','hello',idempotency_key='one')
    assert JobStore(tmp_path).create('p',0,'intent','hello',idempotency_key='one')==j
    c=s.claim(j['job_id'])
    with pytest.raises(Conflict): s.claim(j['job_id'],'other')
    r=answer(j);s.submit(j['job_id'],r,c['lease_token'])
    assert s.submit(j['job_id'],r,c['lease_token'])==r
    assert JobStore(tmp_path).wait(j['job_id'],timeout=.1)==r
    with pytest.raises(Conflict):s.submit(j['job_id'],r|{'output':{}},c['lease_token'])

def test_stale_and_budget(tmp_path):
    s=JobStore(tmp_path);s.configure_budget('p',{'model_decisions':1})
    j=s.create('p',0,'intent','x');c=s.claim(j['job_id']);s.set_revision('p',1)
    with pytest.raises(Conflict):s.submit(j['job_id'],answer(j),c['lease_token'])
    assert s.create('p',1,'task','x')['job_id']
    assert [s.record_progress('a',1,'failure','same')['paused'] for _ in range(3)]==[False,False,True]
    assert not s.record_progress('a',1,'failure','new')['paused']

def test_revision_failure_and_impact(tmp_path):
    s=ProjectStore(tmp_path);s.create('p','test')
    a=s.commit('p',0,[{'id':'asset','type':'AssetBlueprint','content':{'x':1}}],{'kind':'model'})
    ref={k:a['artifacts']['asset'][k] for k in ('id','version','content_hash')}
    s.commit('p',1,[{'id':'scene','type':'SceneSpec','content':{'room':1},'inputs':[ref]}],{'kind':'model'})
    assert s.impact('p',['asset'])['affected']==['asset','scene']
    s.commit('p',2,[{'id':'asset','type':'AssetBlueprint','content':{'x':2}}],{'kind':'model'})
    assert s.get('p')['artifacts']['scene']['freshness']=='stale'
    with pytest.raises(Conflict):s.commit('p',2,[],{'kind':'model'})
    assert s.get('p')['revision']==3
    assert list((tmp_path/'projects/p/failed_candidates').iterdir())
    with pytest.raises(PermissionError):s.publish('p')
    assert not (tmp_path/'releases').exists()

def test_model_cannot_report_check(tmp_path):
    s=ProjectStore(tmp_path);s.create('p','test')
    with pytest.raises(ValueError):s.commit('p',0,[{'id':'c','type':'CheckReport','content':{'outcome':'pass'}}],{'kind':'model'})

def test_expired_lease_increments_attempt_and_rejects_old_token(tmp_path):
    s=JobStore(tmp_path);j=s.create('p',0,'intent','retry safely');first=s.claim(j['job_id'])
    with s.db() as db:db.execute('UPDATE jobs SET expires=0 WHERE id=?',(j['job_id'],))
    second=s.claim(j['job_id']);assert second['attempt']==2
    with pytest.raises(Conflict):s.submit(j['job_id'],answer(j),first['lease_token'])
    s.submit(j['job_id'],answer(j),second['lease_token'])

def test_joint_candidate_refs_resolve_new_versions_atomically(tmp_path):
    s=ProjectStore(tmp_path);s.create('p','joint')
    arts=[{'id':'task','type':'TaskSpec','content':{'goal':'place'},'input_ids':['scene','score']},
          {'id':'score','type':'ScoreSpec','content':{'height':.7},'input_ids':['scene']},
          {'id':'scene','type':'SceneSpec','content':{'x':1}}]
    first=s.commit('p',0,arts,{'kind':'model'})
    arts[2]['content']['x']=2
    second=s.commit('p',1,arts,{'kind':'model'})
    assert all(r['version']==2 for r in second['artifacts']['task']['inputs'])
    assert first['artifacts']['scene']['version']==1
    s.commit('p',2,[{'id':'scene','type':'SceneSpec','content':{'x':3}}],{'kind':'model'})
    assert s.get('p')['artifacts']['task']['freshness']=='stale'
    with pytest.raises(ValueError,match='cycle'):
        s.commit('p',3,[{'id':'a','type':'SceneSpec','content':{},'input_ids':['b']},
                        {'id':'b','type':'TaskSpec','content':{},'input_ids':['a']}],{'kind':'model'})
    with pytest.raises(Conflict,match='Missing candidate'):
        s.commit('p',3,[{'id':'a','type':'SceneSpec','content':{},'input_ids':['missing']}],{'kind':'model'})
    assert s.get('p')['revision']==3
