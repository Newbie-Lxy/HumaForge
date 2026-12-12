"""Failure-sensitive edit propagation, not simulator-success tests."""
import copy
import pytest
from autobench.store import ProjectStore
from autobench.jobs import Conflict

def setup_project(root):
    s=ProjectStore(root);s.create('p','test editable dependency graph')
    for aid,kind,deps in [('blueprint','AssetBlueprint',[]),('other_asset','AssetBundle',[]),('asset','AssetBundle',['blueprint']),('scene','SceneSpec',['asset']),('task','TaskSpec',['scene']),('score','ScoreSpec',['task']),('check','CheckReport',['asset','scene','task','score'])]:
        snap=s.get('p');refs=[{k:snap['artifacts'][dep][k] for k in ('id','version','content_hash')} for dep in deps]
        s.commit('p',snap['revision'],[{'id':aid,'type':kind,'content':{'value':aid,'outcome':'pass'} if aid=='check' else {'value':aid},'inputs':refs}],{'kind':'tool'})
    return s

@pytest.mark.parametrize('aid,affected',[('blueprint',{'blueprint','asset','scene','task','score','check'}),('scene',{'scene','task','score','check'}),('task',{'task','score','check'}),('score',{'score','check'})])
def test_semantic_edits_invalidate_only_dependency_closure(tmp_path,aid,affected):
    s=setup_project(tmp_path);before=s.get('p');old=before['artifacts'][aid]
    assert set(s.impact('p',[aid])['affected'])==affected
    after=s.commit('p',before['revision'],[{'id':aid,'type':old['type'],'content':{'value':'edited'},'inputs':old['inputs']}],{'kind':'user'})
    assert after['evidence']['check']['freshness']=='stale'
    assert after['artifacts']['other_asset']==before['artifacts']['other_asset']
    assert not (tmp_path/'releases').exists()
    with pytest.raises(Conflict):s.publish('p',explicit=True,test_release=True)
    restored=s.restore('p',before['revision']);assert restored['artifacts'][aid]['content_hash']==old['content_hash']
    assert restored['evidence']['check']['freshness']=='stale'

def test_revalidation_requires_new_exact_dependency_binding(tmp_path):
    s=setup_project(tmp_path);before=s.get('p');old=before['artifacts']['score']
    s.commit('p',before['revision'],[{'id':'score','type':'ScoreSpec','content':{'value':'changed'},'inputs':old['inputs']}],{'kind':'user'})
    snap=s.get('p');previous=snap['artifacts']['check'];refs=copy.deepcopy(previous['inputs'])
    refs[-1]={k:snap['artifacts']['score'][k] for k in ('id','version','content_hash')}
    # Same report body, new tested input, new artifact version. Old byte object shared.
    now=s.commit('p',snap['revision'],[{'id':'check','type':'CheckReport','content':s.read_blob(previous['content_hash']),'inputs':refs}],{'kind':'tool','tool':'fixture_validator'})
    assert now['evidence']['check']['freshness']=='current'
    assert now['artifacts']['check']['version']==previous['version']+1
    assert now['artifacts']['check']['content_hash']==previous['content_hash']

def test_lock_rejects_edit_without_changing_last_valid_revision(tmp_path):
    s=setup_project(tmp_path);snap=s.get('p');snap=s.commit('p',snap['revision'],[],{'kind':'user'},locks=['blueprint'])
    with pytest.raises(Conflict):s.commit('p',snap['revision'],[{'id':'blueprint','type':'AssetBlueprint','content':{'value':'forbidden'}}],{'kind':'model'})
    assert s.get('p')['revision']==snap['revision']

def test_derived_override_preserved_and_blocks_silent_rebuild(tmp_path):
    s=setup_project(tmp_path);file=tmp_path/'edited.usda';file.write_text('#usda 1.0\n')
    snap=s.register_override('p','asset',file)
    item=s.read_blob(snap['artifacts']['override.asset']['content_hash'])
    file.write_text('further edit')
    from pathlib import Path
    assert Path(item['file']).read_text()=='#usda 1.0\n'
    assert snap['artifacts']['asset']['freshness']=='stale'
    with pytest.raises(Conflict):s.publish('p',explicit=True,test_release=True)
