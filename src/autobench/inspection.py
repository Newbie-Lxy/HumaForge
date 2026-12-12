"""Read-only visual inspection of the exact saved asset, without model calls.

Only exported OBJ visual geometry is currently supported. No generated code is
loaded or executed; unsupported geometry fails visibly instead of substituting
a box. Rendering and joint posing are done in the browser.
"""
import hashlib
import json
import math
from pathlib import Path
import xml.etree.ElementTree as ET

from .jobs import Conflict
from .store import identifier


def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def numbers(value, default):
    result = [float(x) for x in value.split()] if value else default
    if any(not math.isfinite(x) for x in result):
        raise ValueError('Nonfinite geometry')
    return result


def origin(element):
    node = element.find('origin')
    return {'xyz': numbers(node.get('xyz') if node is not None else None, [0, 0, 0]),
            'rpy': numbers(node.get('rpy') if node is not None else None, [0, 0, 0])}


def inspect_asset(store, project, artifact, revision=None):
    identifier(project)
    snap = store.get(project) if revision is None else store.get(project, revision)
    candidate=artifact.startswith('candidate:')
    if candidate:
        from .selection import candidate_content
        from .jobs import digest
        _,bid,aid=artifact.split(':',2);content=candidate_content(store,project,bid,aid)
        entry={'type':'AssetBundle','version':0,'content_hash':digest(content),'freshness':'unaccepted_candidate'}
    elif artifact.startswith('build:'):
        from .jobs import digest
        _,bid,aid=artifact.split(':',2);identifier(bid);identifier(aid)
        record=json.loads((store.root/'builds'/bid/'build.json').read_text())
        if record['project']!=project:raise Conflict('构建产物不属于当前项目')
        item=record['assets'][aid]
        if item.get('state')!='ready':raise ValueError('此物体尚未生成并通过原生检查')
        content=item['result']['content']
        entry={'type':'AssetBundle','version':0,'content_hash':digest(content),'freshness':'build_checkpoint'}
    else:
        entry = snap['artifacts'].get(artifact)
        content=store.read_blob(entry['content_hash']) if entry else None
    if entry and (entry['type']=='SceneSpec' or content.get('runtime_asset',{}).get('format')=='native_usd'):
        return inspect_usd(store,project,artifact,entry,content,snap)
    if not entry or entry['type'] != 'AssetBundle':
        raise ValueError('请选择已保存的物体资产；蓝图和场景可在对应产物卡查看。')
    runtime = content.get('runtime_asset', {}) or {'source_exports':content.get('source_exports'),'source_urdf_sha256':content.get('source',{}).get('sha256'),'candidate_id':content.get('candidate_id'),'asset_id':content.get('id')}
    exports = Path(runtime.get('source_exports') or '').resolve()
    urdf = exports / 'object.urdf'
    if not exports.is_relative_to(store.root.resolve()) or not urdf.is_file():
        raise ValueError('此资产尚无工作区内可读取的 URDF，不能生成真实几何视图。')
    expected = runtime.get('source_urdf_sha256')
    if not expected or sha(urdf) != expected:
        raise Conflict('资产源文件已变化或缺少哈希，不能将其显示成当前版本。')
    tree = ET.fromstring(urdf.read_bytes())
    hashes = {str(urdf): expected}
    manifest_path = exports / ('manifest.json' if candidate else 'export_manifest.json')
    manifest = json.loads(manifest_path.read_text()) if manifest_path.is_file() else {}
    if manifest.get('candidate_id') != runtime.get('candidate_id') or not manifest.get('artifacts'):
        raise Conflict('缺少与当前候选绑定的导出清单，不能核对网格来源。')
    materials = {m.get('name'): numbers(m.find('color').get('rgba'), [.6,.6,.6,1])
                 for m in tree.findall('material') if m.find('color') is not None}
    meshes = []
    count = 0
    for link in tree.findall('link'):
        for visual in link.findall('visual'):
            mesh = visual.find('geometry/mesh')
            if mesh is None:
                raise ValueError('当前查看器只支持导出的 OBJ 网格；该资产含其他几何，未使用替代形状。')
            path = (exports / mesh.get('filename', '')).resolve()
            if not path.is_relative_to(exports) or path.suffix.lower() != '.obj' or path.stat().st_size > 20_000_000:
                raise ValueError('Unsupported or oversized mesh')
            hashes[str(path)] = sha(path)
            recorded = manifest['artifacts'].get(str(path.relative_to(exports)), {}).get('sha256')
            if recorded != hashes[str(path)]:
                raise Conflict('网格与候选导出清单不一致，请重新检查源文件。')
            vertices, faces = [], []
            for line in path.read_text().splitlines():
                fields = line.split()
                if fields and fields[0] == 'v':
                    vertices.append(numbers(' '.join(fields[1:4]), []))
                elif fields and fields[0] == 'f':
                    indices = [int(v.split('/')[0]) for v in fields[1:]]
                    indices = [i-1 if i>0 else len(vertices)+i for i in indices]
                    if any(i<0 or i>=len(vertices) for i in indices):
                        raise ValueError('Invalid mesh index')
                    faces.extend([[indices[0], indices[i], indices[i+1]] for i in range(1,len(indices)-1)])
            count += len(faces)
            if count > 400000:
                raise ValueError('网格过大，当前浏览器查看器最多显示 400000 个三角面。')
            material = visual.find('material')
            color = material.find('color') if material is not None else None
            rgba = numbers(color.get('rgba'), [.6,.6,.6,1]) if color is not None else materials.get(material.get('name') if material is not None else '', [.6,.6,.6,1])
            meshes.append({'link':link.get('name'),'name':visual.get('name'),'origin':origin(visual),
                           'scale':numbers(mesh.get('scale'),[1,1,1]),'vertices':vertices,'faces':faces,'color':rgba})
    joints=[]
    for j in tree.findall('joint'):
        axis=j.find('axis');limit=j.find('limit')
        joints.append({'name':j.get('name'),'type':j.get('type'),'parent':j.find('parent').get('link'),
                       'child':j.find('child').get('link'),'origin':origin(j),
                       'axis':numbers(axis.get('xyz') if axis is not None else None,[1,0,0]),
                       'lower':float(limit.get('lower','0')) if limit is not None else 0,
                       'upper':float(limit.get('upper','0')) if limit is not None else 0})
    # Recheck source files after parsing, so a concurrent export cannot mix versions.
    if any(sha(Path(p))!=h for p,h in hashes.items()):
        raise Conflict('Source changed while reading geometry')
    return {'project':project,'project_revision':snap['revision'],'artifact_id':artifact,
            'artifact_version':entry['version'],'content_hash':entry['content_hash'],
            'freshness':entry.get('freshness'),'asset_id':runtime.get('asset_id'),
            'artifact_content':content,
            'meshes':meshes,'joints':joints,'source_hashes':hashes,'triangles':count,
            'scope':(content['scope'] if candidate else '')+'真实 URDF 视觉网格与关节姿态；平面材质色，不显示纹理或碰撞体，不是物理仿真或验收结果。'}


def inspect_usd(store,project,artifact,entry,content,snap):
    import subprocess,yaml
    from .jobs import digest,atomic_json
    from .runtime.assembly import assemble_scene
    package=Path(__file__).resolve().parents[2]
    paths=yaml.safe_load((package/'configs/local_paths.yaml').read_text())
    python=(paths.get('usd_python') or paths['scenesmith_python'])
    directory=store.root/'inspection_cache'/digest([project,artifact,entry['content_hash'],[(k,v['content_hash']) for k,v in snap['artifacts'].items() if v['type']=='AssetBundle'],sha(package/'scripts/inspect_usd.py')]);directory.mkdir(parents=True,exist_ok=True)
    dependencies={}
    if entry['type']=='SceneSpec':
        scene,dependencies,actions,refs=assemble_scene(store,snap,content,{'runtime_scene':{'entities':[]}})
        if actions:raise ValueError('场景中的资产尚未转换，请先完成资产准备再查看')
        source=directory/'scene.usda';spec=directory/'scene.json'
        if not source.exists():
            atomic_json(spec,scene)
            subprocess.run([python,str(package/'scripts/materialize_scene.py'),'--spec',str(spec),'--out',str(source)],capture_output=True,text=True,timeout=60,check=True)
    else:
        runtime=content['runtime_asset'];source=Path(runtime['usd_path'])
        dependencies=dict(runtime.get('dependency_sha256',{}));dependencies[str(source)]=runtime['usd_sha256']
    if any(sha(Path(p))!=h for p,h in dependencies.items()):raise Conflict('USD来源已变化，请重新绑定后查看')
    output=directory/'mesh.json'
    if not output.is_file():
        result=subprocess.run([python,str(package/'scripts/inspect_usd.py'),'--source',str(source),'--out',str(output)],capture_output=True,text=True,timeout=90)
        if result.returncode:raise ValueError('USD真实网格读取失败：'+result.stderr[-1500:])
    data=json.loads(output.read_text())
    if any(sha(Path(p))!=h for p,h in data['source_hashes'].items()):raise Conflict('缓存对应源文件已变化，请重新检查来源')
    data['source_hashes'].update(dependencies)
    return {**data,'project':project,'project_revision':snap['revision'],'artifact_id':artifact,'artifact_version':entry['version'],
            'content_hash':entry['content_hash'],'freshness':entry.get('freshness'),'asset_id':content.get('name','所选场景' if entry['type']=='SceneSpec' else '所选物体'),
            'artifact_content':content,'entities':content.get('runtime_scene',{}).get('entities',[]),
            'robot_preview':{'included':False,'reason':'机器人由运行器单独载入，本静态场景文件不含机械臂；方块是支撑底座。完整机器人动作请查看已录制运行。'} if entry['type']=='SceneSpec' else None,
            'scope':'已保存版本的真实几何预览；拖动只改变浏览器视角，不是实时仿真或摄像头。平面色材质，地面不参与取景；不证明可达或任务成功。'}
