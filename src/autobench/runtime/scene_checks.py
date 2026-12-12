"""Offline scene/goal binding checks against actual composed support geometry."""
import json,subprocess,hashlib,math
from pathlib import Path
from autobench.jobs import atomic_json,digest


def check_handle_scene(spec,workspace,paths):
    binding=spec['score']['handle_binding'];entities={e['id']:e for e in spec['scene']['entities']}
    support=entities[binding['support_entity']];cup=entities[binding['cup_entity']]
    if support.get('motion')!='fixed':raise ValueError('Handle score support must be a fixed, measured surface')
    source=Path(support['usd_path']);script=Path(__file__).resolve().parents[3]/'scripts/support_geometry.py'
    cache=Path(workspace)/'geometry_checks'/(digest([support['sha256'],hashlib.sha256(script.read_bytes()).hexdigest()])+'.json')
    if cache.exists():face=json.loads(cache.read_text())
    else:
        p=subprocess.run([(paths.get('usd_python') or paths['scenesmith_python']),str(script),'--source',str(source)],capture_output=True,text=True,timeout=60)
        if p.returncode:raise ValueError(p.stderr[-1200:])
        face=json.loads(p.stdout.strip().splitlines()[-1]);atomic_json(cache,face)
    w,x,y,z=support['pose']['quaternion_wxyz']
    if abs(x)+abs(y)>1e-7:raise ValueError('Scorer rectangular support binding requires horizontal surface')
    yaw=2*math.atan2(z,w)
    if abs(math.sin(2*yaw))>1e-6:raise ValueError('Scorer axis-aligned bounds require support yaw in 90-degree increments')
    tx,ty,tz=support['pose']['xyz'];lo,hi,bottom,top=face['bounds_xy'];c,s=math.cos(yaw),math.sin(yaw)
    points=[(tx+c*a-s*b,ty+s*a+c*b) for a,b in [(lo,bottom),(hi,bottom),(hi,top),(lo,top)]]
    bounds=[min(p[0] for p in points),max(p[0] for p in points),min(p[1] for p in points),max(p[1] for p in points)];height=face['height']+tz
    if abs(height-binding['support_height'])>1e-5 or any(abs(a-b)>1e-5 for a,b in zip(bounds,binding['support_bounds_xy'])):
        raise ValueError('Scene moved but score target differs from actual native support: '+json.dumps({'support_entity':support['id'],'height':height,'bounds_xy':bounds}))
    if abs(cup['mass_kg']-binding['cup_mass_kg'])>1e-6:raise ValueError('Score cup mass differs from actual converted asset')
    final=next((s for s in reversed(spec['task']['stages']) if s['controller']=='droid_object_pose' and s['object_entity']==cup['id']),None)
    target=final['target_pose']['xyz'] if final else None;r=binding['cup_radius']
    target_ok=bool(target and bounds[0]+r<=target[0]<=bounds[1]-r and bounds[2]+r<=target[1]<=bounds[3]-r and abs(target[2]+binding['cup_bottom_local_z']-height)<.02)
    if final and not target_ok:raise ValueError('Reference placement target does not match the selected support region')
    return {'scope':'Actual native flat box support geometry and reference target; no whole-task reachability or physics proof',
            'support_entity':support['id'],'source_face':face['prim'],'height':height,'bounds_xy':bounds,'reference_target_matches':target_ok}


def check_candidate_tasks(store,snapshot,artifact_ids,paths):
    from .assembly import assemble_scene
    from .declarative import analyze
    results={}
    for aid in artifact_ids:
        entry=snapshot['artifacts'][aid]
        if entry['type']!='TaskSpec':continue
        task=store.read_blob(entry['content_hash']);bindings=task.get('run_bindings',{})
        defaults={'scene':'scene.layout','score':'score','protocol':'protocol','robot_profile':'robot_profile','scene_instance':'scene.instance','binding':'scene.bindings'}
        ids={k:bindings.get(k,v) for k,v in defaults.items()}
        missing=[v for v in ids.values() if v not in snapshot['artifacts']]
        if missing:results[aid]={'ready':False,'missing':missing,'scope':'可编辑草案，运行依赖尚缺失'};continue
        bodies={k:store.read_blob(snapshot['artifacts'][v]['content_hash']) for k,v in ids.items()}
        scene,deps,actions,refs=assemble_scene(store,snapshot,bodies['scene'],bodies['scene_instance'])
        spec={'task':task,'scene':scene,'score':bodies['score'],'protocol':bodies['protocol'],'robot_profile':bodies['robot_profile'],'bindings':bodies['binding']}
        ready=analyze(spec)
        if spec['score'].get('implementation') in ('autobench.handle-transfer.v1','autobench.handle-transfer.v2') and not actions:
            ready['scene_task_consistency']=check_handle_scene(spec,store.root,paths)
        results[aid]={'ready':ready['executable'] and not actions,'checks':ready,'prepare_actions':actions,'source_refs':refs}
    return results
