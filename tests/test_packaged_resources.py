import hashlib
import json
import pytest,sys
from autobench.registry import ResourceRegistry
from autobench.build_pipeline import BuildPipeline, search_resources
from autobench.jobs import Conflict


def library(tmp_path):
    root=tmp_path/'library';root.mkdir()
    usd=root/'door.usda';usd.write_text('#usda 1.0\n(defaultPrim = "Door")\ndef Xform "Door" {}\n')
    row={'id':'humaforge:door','provider':'humaforge','source':'door.usda',
         'source_hash':hashlib.sha256(usd.read_bytes()).hexdigest(),
         'dimensions_m':[.2,.4,.5],'joints':[{'name':'hinge','type':'revolute'}],
         'operations':[],'provenance':{'asset_id':'door'}}
    (root/'resource_inventory.json').write_text(json.dumps([row]))
    return {'asset_library':str(root),'usd_python':sys.executable},usd


def test_packaged_asset_discovery_without_legacy_backend(tmp_path):
    paths,usd=library(tmp_path)
    result=search_resources(tmp_path/'work',paths,{'providers':['humaforge'],'joint_types':['revolute']})
    assert len(result['matches'])==1
    assert result['matches'][0]['source']==str(usd)
    assert result['diagnostics']==[]
    assert not search_resources(tmp_path/'work',paths,{'joint_types':['prismatic']})['matches']


def test_selected_packaged_source_can_be_reused_and_detects_change(tmp_path):
    paths,usd=library(tmp_path)
    row=ResourceRegistry(paths).inventory()[0]
    pipeline=BuildPipeline(tmp_path/'work',paths)
    result=pipeline._resource({'id':'task_door','resource_id':row['id']},{'search':{'matches':[row]}})
    assert result['content']['source']['format']=='usda'
    assert result['content']['source']['path']==str(usd)
    usd.write_text('#usda 1.0\ndef Xform "Changed" {}\n')
    with pytest.raises(Conflict):
        pipeline._resource({'id':'task_door','resource_id':row['id']},{'search':{'matches':[row]}})
    assert ResourceRegistry(paths).inventory()==[]


def test_packaged_path_cannot_escape_library(tmp_path):
    paths,_=library(tmp_path)
    index=tmp_path/'library/resource_inventory.json'
    rows=json.loads(index.read_text());rows[0]['source']='../outside.usda';index.write_text(json.dumps(rows))
    with pytest.raises(ValueError,match='escapes'):
        ResourceRegistry(paths).inventory()
