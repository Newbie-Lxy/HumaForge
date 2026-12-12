"""Bind authored placements to verified build.import sources, without simulation."""
from __future__ import annotations
import copy
import hashlib
import json
from pathlib import Path


def sha(path):return hashlib.sha256(Path(path).read_bytes()).hexdigest()

def assemble_scene(store,snapshot,authored,instance):
    """Return runtime scene, verified source hashes, prerequisites and source refs.

    Tool-owned room/asset paths take precedence over model-authored placement.
    Missing conversion creates a preparation action, never a fabricated USD.
    """
    native=instance['runtime_scene']
    layout=copy.deepcopy(authored.get('runtime_scene',{}))
    layout.setdefault('camera',copy.deepcopy(authored.get('camera',{'position':[2,-3,2],'look_at':[0,0,.8]})))
    layout.setdefault('light',copy.deepcopy(authored.get('light',{'kind':'DomeLight','intensity':2000})))
    entities=layout.setdefault('entities',[]);dependencies={};actions=[];refs=[]
    native_ids=set()
    if 'entities' in native:
        base=copy.deepcopy(native['entities']);native_ids={e['id'] for e in base}
        if native_ids.intersection(e['id'] for e in entities):raise ValueError('Authored instance duplicates native scene entity')
        entities[:0]=base
        dependencies.update(native.get('dependency_hashes',{}))
    else:
        room=Path(native['room_usd']).resolve()
        if sha(room)!=native['room_usd_sha256']:raise ValueError('Tool-owned room USD changed')
        for path,expected in native.get('dependency_hashes',{}).items():
            if sha(path)!=expected:raise ValueError('Tool-owned room dependency changed: '+path)
            dependencies[str(Path(path).resolve())]=expected
        translation=native.get('room_translation',native.get('room_translation_xyz_m',[0,0,0]))
        entities.insert(0,{'id':'native_room','kind':'usd_static','usd_path':str(room),'sha256':sha(room),
            'pose':{'xyz':translation,'quaternion_wxyz':[1,0,0,0]},'source':'tool-owned SceneInstance'})
    for entity in entities:
        if not entity.get('asset_ref'):
            if entity.get('kind','').startswith('usd_') and entity['id'] not in native_ids and entity['id']!='native_room':raise ValueError('Authored USD entity requires tool-owned asset_ref')
            continue
        aid=entity['asset_ref'];entry=snapshot['artifacts'][aid]
        if entry['type']!='AssetBundle' or entry.get('producer',{}).get('kind')!='tool':raise ValueError('asset_ref must name a tool-owned AssetBundle')
        if entry.get('freshness')=='stale':raise ValueError('Stale asset source: '+aid)
        refs.append({k:entry[k] for k in ('id','version','content_hash')})
        asset=store.read_blob(entry['content_hash']);source=asset.get('source',{})
        runtime=asset.get('runtime_asset',{})
        if runtime.get('format')=='native_usd':
            if not source.get('path') or sha(source['path'])!=source.get('sha256'):raise ValueError('Native USD source identity changed')
            for path,h in runtime['dependency_sha256'].items():
                if sha(path)!=h:raise ValueError('Native USD dependency changed: '+path)
                dependencies[path]=h
            if sha(runtime['usd_path'])!=runtime['usd_sha256']:raise ValueError('Native USD composition changed')
            if runtime.get('packaged_library'):
                entity.update(kind=runtime['runtime_kind'],usd_path=runtime['usd_path'],sha256=runtime['usd_sha256'])
                if entity['kind']=='usd_rigid':entity.setdefault('motion','fixed')
                if entity['kind']=='usd_articulation':entity.setdefault('actuation','passive')
                continue
            if entity.get('motion')!='fixed':raise ValueError('Native fixture import only validates fixed placement; free-body mass/inertia requires separate checks')
            entity.update(kind='usd_rigid',usd_path=runtime['usd_path'],sha256=runtime['usd_sha256'])
            continue
        source_dir=asset.get('source_exports',runtime.get('source_exports'))
        source_path=source.get('path',str(Path(source_dir)/'object.urdf') if source_dir else None)
        expected=source.get('sha256',runtime.get('source_urdf_sha256'))
        if not source_path or not expected or sha(source_path)!=expected:raise ValueError('Asset URDF source hash mismatch: '+aid)
        dependencies[str(Path(source_path).resolve())]=expected
        for resource in asset.get('resources',[]):
            path=Path(source_path).parent/resource['uri']
            if not resource.get('sha256') or sha(path)!=resource['sha256']:raise ValueError('Unresolved or changed asset resource: '+aid)
            dependencies[str(path.resolve())]=resource['sha256']
        usd_dir=runtime.get('usd_dir')
        if not usd_dir:
            entity['kind']='unconverted_asset'
            actions.append({'kind':'convert_artisan','asset_ref':aid,'source_exports':str(Path(source_path).parent),
                'source_urdf_sha256':expected,'motion':entity.get('motion','articulated'),
                'requires':'assets.convert with explicit motion; tool-owned runtime_asset import'})
            continue
        report_path=Path(usd_dir)/'conversion.json'
        if not runtime.get('conversion_sha256') or sha(report_path)!=runtime['conversion_sha256']:raise ValueError('Asset conversion report hash mismatch: '+aid)
        report=json.loads(report_path.read_text());dependencies[str(report_path.resolve())]=sha(report_path)
        if report.get('pass') is not True:raise ValueError('Asset conversion has not passed: '+aid)
        for relative,h in report['source_hashes'].items():
            path=Path(source_path).parent/relative
            if sha(path)!=h:raise ValueError('Converted asset source changed: '+aid)
            dependencies[str(path.resolve())]=h
        for joint,value in entity.get('joint_positions',{}).items():
            if joint not in report['joints']:raise ValueError('Unknown movable source joint: '+joint)
            limits=report['joints'][joint].get('limits',{})
            if 'lower' in limits and not limits['lower']<=value<=limits['upper']:raise ValueError('Initial joint state outside source limits: '+joint)
        usd=Path(usd_dir)/'object.usd'
        expected_usd=runtime.get('usd_sha256') or asset.get('backend_conversion',{}).get('manifest',{}).get('output_sha256',{}).get('converted/object.usd')
        if not expected_usd or sha(usd)!=expected_usd:raise ValueError('Converted asset USD hash missing or changed: '+aid)
        entity['usd_path']=str(usd.resolve());entity['sha256']=sha(usd)
        if runtime.get('runtime_kind')=='usd_rigid':
            if entity.get('motion',runtime['motion'])!=runtime['motion']:raise ValueError('Scene motion differs from converted asset: '+aid)
            entity.update(kind='usd_rigid',motion=runtime['motion'],mass_kg=runtime['mass_kg'])
        else:entity['kind']='usd_articulation';entity.setdefault('actuation','passive')
        entity.setdefault('damping',report.get('passive_damping',0.))
        entity['conversion_report']=str((Path(usd_dir)/'conversion.json').resolve())
    return layout,dependencies,actions,refs
