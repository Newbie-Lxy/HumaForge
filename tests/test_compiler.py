import copy
import hashlib
import math
import json
from pathlib import Path
import pytest
from autobench.compiler import compile_bound_cabinet, REQUIRED, THRESHOLDS
from autobench.jobs import digest

class Store:
    def __init__(self,root):
        self.root=root
        source=root/'generated';source.mkdir();(source/'object.urdf').write_text('urdf')
        usd=root/'usd';usd.mkdir();(usd/'object.usd').write_text('usd');(usd/'conversion.json').write_text(json.dumps({'pass':True,'source_hashes':{'object.urdf':hashlib.sha256(b'urdf').hexdigest()}}))
        room=root/'room.usda';room.write_text('room')
        self.blobs={}
        data={k:{} for k in REQUIRED}
        data.update(scene={'camera':{'position':[-1,-1.6,.8],'look_at':[.45,0,-.1],'optical_convention':'OpenGL'},'light':{'kind':'DomeLight','intensity':2000},'instances':[{'asset_id':'new','pose':{'xyz':[.8,0,-.697],'quaternion_wxyz':[math.cos(1.57/2),0,0,math.sin(1.57/2)]}}],'room':{'size':[5,4,2.5],'source_world_transform':{'xyz':[-2.5,-2,-.697]}}},protocol={'backend':'isaac','robot':'droid','shape':[8],'pose_order':'xyz+quaternion_wxyz','action_frame':'robot_base','control_hz':15,'control_decimation':8,'physics_dt':1/120,'synchronous':True,'action_mode':'absolute_tcp_pose_gripper','episode_seconds':40,'tcp':{'body_name':'base_link','xyz':[0,0,0],'quaternion_wxyz':[1,0,0,0],'parent_frame':'robot_base'}},
          task={'initial_state':{'door_joint_rad':.55,'door_speed_rad_s':0},'randomization':{'seed':7},'instruction':'close'},
          score={'implementation':'integration.task_support:ClosedReleasedStable','semantic_version':'robolab-artisan-close-v1','thresholds':THRESHOLDS,'sampling':{'score_hz':15,'contact_hz':120}},
          asset_bundle={'runtime_asset':{'asset_id':'new','source_exports':str(source),'usd_dir':str(usd),'candidate_id':'abc','source_urdf_sha256':hashlib.sha256(b'urdf').hexdigest()}},
          scene_instance={'source_room_size_xyz_m':[5,4,2.5],'runtime_scene':{'asset_xyz_m':[.8,0,-.697],'asset_yaw_rad':1.57,'room_usd':str(room),'room_translation_xyz_m':[-2.5,-2,-.697],'room_source_sha256':'source','room_usd_sha256':hashlib.sha256(b'room').hexdigest()}},
          binding={'bindings':{'door_joint':'new_joint','door_link':'new_door','hinge_asset_xyz_m':[.2,.2,.2],'contact_radius_m':.4,'contact_height_asset_m':.65,'panel_front_offset_m':.01}},
          robot_profile={'robot':'droid','body_name':'base_link','tcp_offset_xyz_m':[0,0,0],'tcp_offset_quaternion_wxyz':[1,0,0,0]})
        self.snapshot={'id':'project','revision':2,'artifacts':{}}
        for aid,body in data.items():
            h=digest(body);self.blobs[h]=body
            self.snapshot['artifacts'][aid]={'id':aid,'type':REQUIRED[aid],'version':1,'content_hash':h,'inputs':[],'producer':{'kind':'tool' if REQUIRED[aid] in ('AssetBundle','SceneInstance') else 'model'}}
    def get(self,*args):return self.snapshot
    def read_blob(self,h):return copy.deepcopy(self.blobs[h])
    def change(self,aid,fn):
        e=self.snapshot['artifacts'][aid];b=copy.deepcopy(self.blobs[e['content_hash']]);fn(b);h=digest(b);self.blobs[h]=b;e['content_hash']=h

def test_compilation_uses_frozen_blobs_and_bindings(tmp_path):
    s=Store(tmp_path);result=compile_bound_cabinet(s,s.snapshot,tmp_path/'out')
    assert result['spec']['bindings']['door_joint']=='new_joint'
    assert result['spec']['task']['seed']==7
    assert result['request']['reserved_simulation_seconds']==80
    assert result['request']['snapshot_hash']==digest(s.snapshot)
    assert len(result['manifest']['artifact_inputs'])==9

@pytest.mark.parametrize('case',['threshold','stale','corrupt_source','foreign_snapshot','tcp','scene_dimensions','room_bytes'])
def test_unsupported_or_unfrozen_input_fails_before_output(tmp_path,case):
    s=Store(tmp_path);snap=s.snapshot
    if case=='threshold':s.change('score',lambda b:b['thresholds'].update(release_force_N=2))
    if case=='stale':snap['artifacts']['task']['freshness']='stale'
    if case=='corrupt_source':(tmp_path/'generated/object.urdf').write_text('changed')
    if case=='foreign_snapshot':snap=copy.deepcopy(snap);snap['revision']=3
    if case=='scene_dimensions':s.change('scene',lambda b:b['room'].update(size=[4,4,2.8]))
    if case=='room_bytes':(tmp_path/'room.usda').write_text('changed room')
    if case=='tcp':s.change('robot_profile',lambda b:b.update(tcp_offset_xyz_m=[0,0,.2]))
    with pytest.raises(ValueError):compile_bound_cabinet(s,snap,tmp_path/'out')
    assert not (tmp_path/'out').exists()


def test_pipeline_aliases_and_no_invented_blueprint(tmp_path):
    s=Store(tmp_path)
    for old,new in [('scene','scene.layout'),('scene_instance','scene.instance'),('asset_bundle','asset.cabinet')]:
        entry=s.snapshot['artifacts'].pop(old);entry['id']=new;s.snapshot['artifacts'][new]=entry
    del s.snapshot['artifacts']['cabinet_blueprint']
    result=compile_bound_cabinet(s,s.snapshot,tmp_path/'out')
    ids={r['id'] for r in result['manifest']['artifact_inputs']}
    assert 'asset.cabinet' in ids and 'scene.instance' in ids and 'cabinet_blueprint' not in ids
    assert result['spec']['task']['initial_angle_rad']==.55


@pytest.mark.parametrize('aid',['asset_bundle','scene_instance'])
def test_model_cannot_self_certify_runtime_sources(tmp_path,aid):
    s=Store(tmp_path);s.snapshot['artifacts'][aid]['producer']={'kind':'model'}
    with pytest.raises(ValueError,match='tool-owned'):compile_bound_cabinet(s,s.snapshot,tmp_path/'out')
