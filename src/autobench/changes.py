"""Classify concrete artifact diffs; labels alone never assert physics validity."""

def changed_paths(old,new,prefix=''):
    if old==new:return []
    if isinstance(old,dict) and isinstance(new,dict):
        return [p for key in old.keys()|new.keys() for p in changed_paths(old.get(key),new.get(key),prefix+'.'+key)]
    if isinstance(old,list) and isinstance(new,list) and len(old)==len(new):
        return [p for i,(a,b) in enumerate(zip(old,new)) for p in changed_paths(a,b,prefix+'.'+str(i))]
    return [prefix.strip('.')]

def classify(kind,old,new):
    paths=changed_paths(old,new)
    if not paths:return {'category':'unchanged','paths':[],'required':[]}
    roots={p.split('.')[0] for p in paths}
    if roots<={'name','label','description','notes','tags'}:category='name_notes';checks=[]
    elif kind in ('RobotProfile','ProtocolSpec'):category='robot_control';checks=['动作绑定','受影响策略评测']
    elif kind in ('TaskSpec','ScoreSpec'):category='task_scoring';checks=['目标与评分一致性','旧评分过期；完整原始状态可离线重算，否则重跑']
    elif kind=='SceneSpec' and all(any(key in p.split('.') for key in ('pose','position','xyz','quaternion_wxyz','camera')) for p in paths):category='instance_pose';checks=['实例碰撞与支撑','任务目标区域与可达性','受影响任务重验']
    elif all(any(key in p.split('.') for key in ('color','materials','texture','appearance','render_material')) for p in paths):category='appearance';checks=['渲染','受影响RGB策略评测；不要求重建几何']
    elif all(any(key in p.split('.') for key in ('mass','mass_kg','inertia','friction','restitution','damping')) for p in paths):category='physics';checks=['物理参数检查','受影响任务重验']
    else:category='geometry_binding';checks=['几何与碰撞','相关场景和操作部位绑定','受影响任务重验']
    return {'category':category,'paths':paths,'required':checks}
