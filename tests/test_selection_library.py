import pytest
from autobench.jobs import Conflict
from autobench.store import ProjectStore
from autobench.selection import resolve_selection
from autobench.library import Library

def fixture(tmp_path):
    s=ProjectStore(tmp_path);s.create('p','test')
    s.commit('p',0,[{'id':'score','type':'ScoreSpec','content':{'description':'rule: release','threshold':.1}}],{'kind':'user'})
    a=s.get('p')['artifacts']['score'];return s,{'kind':'artifact','id':'score','hash':a['content_hash']}

def test_selected_context_has_real_content_rejects_stale_foreign(tmp_path):
    s,target=fixture(tmp_path);r=resolve_selection(s,'p',[target]);assert r[0]['content']['threshold']==.1
    with pytest.raises(Conflict):resolve_selection(s,'p',[{**target,'hash':'incorrect'}])
    s.create('other','other')
    with pytest.raises(Conflict):resolve_selection(s,'other',[target])
    assert len(resolve_selection(s,'p',[target,target]))==1

def test_archive_reversible_does_not_delete_sources_or_call_models(tmp_path):
    s,target=fixture(tmp_path);lib=Library(tmp_path);snap=s.get('p')
    lib.archive('p',True);assert 'p' in lib.archived();assert s.get('p')==snap
    assert lib.items()==[]  # Scores are project artifacts, not library objects.
    lib.archive('p',False);assert not lib.archived()
    with pytest.raises(ValueError):lib.annotate('p:score','release','contact only',['stable','release'])
    assert s.get('p')==snap and not s.jobs.list()

def test_repair_keeps_verified_historical_candidate_inspectable(tmp_path):
    import hashlib,json
    from autobench.selection import candidate_content
    s,_=fixture(tmp_path);case=tmp_path/'native/case';old=case/'repair_history/round_01'
    for folder,code in ((old,'old source'),(case,'new source')):
        (folder/'candidate').mkdir(parents=True,exist_ok=True)
        (folder/'model.py').write_text(code);(folder/'blueprint.json').write_text('{}')
        (folder/'candidate/object.urdf').write_text('<robot/>')
        (folder/'candidate/manifest.json').write_text(json.dumps({'model_sha256':hashlib.sha256(b'old source').hexdigest(),'candidate_id':'old'}))
    build=tmp_path/'builds/b';build.mkdir(parents=True)
    (build/'build.json').write_text(json.dumps({'project':'p','assets':{'cup':{'native_status':{'case':str(case)}}}}))
    result=candidate_content(s,'p','b','cup')
    assert result['historical'] and result['archive']=='round_01'
    assert result['source_exports']==str(old/'candidate')
    (old/'model.py').write_text('tampered archived source')
    with pytest.raises(Conflict):candidate_content(s,'p','b','cup')


def test_object_lifecycle_reuse_preserves_exact_history(tmp_path):
    s=ProjectStore(tmp_path);s.create('p','cup');s.create('q','other')
    old=s.commit('p',0,[{'id':'cup','type':'AssetBundle','content':{'name':'把手杯','source':{'path':'immutable'}}}],{'kind':'tool'})
    lib=Library(tmp_path);row=lib.items()[0]
    lib.annotate(row['id'],'地面杯','备注',['杯子'])
    reused=lib.reuse(row['id'],row['version'],row['hash'],'q',0,'shared')
    assert reused['artifacts']['shared']['content_hash']==row['hash']
    lib.withdraw(row['id'],True)
    assert not any(x['id']==row['id'] for x in lib.items())
    assert s.get('p')==old
    assert s.read_blob(reused['artifacts']['shared']['content_hash'])['name']=='把手杯'
    lib.withdraw(row['id'],False)
    assert next(x for x in lib.items() if x['id']==row['id'])['label']=='地面杯'


def test_explicit_history_selection_keeps_current_and_checks_project(tmp_path):
    s,target=fixture(tmp_path)
    old=s.get('p');s.commit('p',1,[{'id':'score','type':'ScoreSpec','content':{'threshold':.2}}],{'kind':'user'})
    with pytest.raises(Conflict):resolve_selection(s,'p',[target])
    selected=resolve_selection(s,'p',[{**target,'project_revision':1}])[0]
    assert selected['historical'] and selected['content']['threshold']==.1
    assert selected['current_ref']['version']==2
    assert s.get('p')['revision']==2 and s.get('p',1)==old
    s.create('other','other')
    with pytest.raises(KeyError):resolve_selection(s,'other',[{**target,'project_revision':1}])
    with pytest.raises(Conflict):resolve_selection(s,'p',[{**target,'project_revision':1,'hash':'wrong'}])


def test_preview_hash_invalidates_same_size_rewrite(tmp_path):
    from autobench.preview_cache import verified_preview_hash
    p=tmp_path/'video.mp4';p.write_bytes(b'old');old=verified_preview_hash(p)
    p.write_bytes(b'new');assert verified_preview_hash(p)!=old
