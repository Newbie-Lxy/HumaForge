"""Explicit, unaccepted Isaac G1 Dex1 candidate from existing BiGym2 resources.

No asset attachment or object pose writes. Preparation is CPU/XML only; the
Isaac factory is opt-in and requires an audited 33-joint converted model.
"""
from __future__ import annotations
import copy
import hashlib
import json
import math
from pathlib import Path
import shutil
import xml.etree.ElementTree as ET

FINGERS=tuple(f'{side}_dex1_finger_joint_{i}' for side in ('left','right') for i in (1,2))
CANDIDATE_USD_DIRECTORIES={'bigym_g1_dex1_v1':'g1_dex1_full_audited_v2',
                           'bigym_g1_dex1_v2':'g1_dex1_full_audited_v3'}
OPEN=.0245
CLOSED=-.02
RATE=.2
KP=2000.
KD=30.
EFFORT=20.
BODY=tuple(f'{s}_{j}_joint' for s in ('left','right') for j in ('hip_pitch','hip_roll','hip_yaw','knee','ankle_pitch','ankle_roll'))+('waist_yaw_joint','waist_roll_joint','waist_pitch_joint')+tuple(f'{s}_{j}_joint' for s in ('left','right') for j in ('shoulder_pitch','shoulder_roll','shoulder_yaw','elbow','wrist_roll','wrist_pitch','wrist_yaw'))

def sha(path):return hashlib.sha256(Path(path).read_bytes()).hexdigest()

def hand_targets(closure,previous,dt=.02):
    """0=open/1=closed, paired physical slide targets, BiGym native slew limit."""
    if len(closure)!=2 or len(previous)!=4:raise ValueError('Two hand commands and four physical finger states required')
    if not math.isfinite(dt) or not 0<dt<=.02:raise ValueError('Control dt must be in (0,.02]')
    if any(type(x) not in (int,float) or not math.isfinite(x) or not 0<=x<=1 for x in closure):raise ValueError('Closure must be finite in [0,1]')
    if any(not math.isfinite(x) or not CLOSED-1e-6<=x<=OPEN+1e-6 for x in previous):raise ValueError('Finger state outside source limits')
    desired=[OPEN+(CLOSED-OPEN)*closure[i//2] for i in range(4)]
    return [max(CLOSED,min(OPEN,q+max(-RATE*dt,min(RATE*dt,t-q)))) for q,t in zip(previous,desired)]

def inspect_sources(robolab,bigym):
    robolab=Path(robolab);bigym=Path(bigym)
    paths={'deployed_xml':robolab/'integration/wbc/source/g1_gear_wbc.xml',
        'dexterous_urdf':robolab/'integration/wbc/source/g1_29dof_with_hand.urdf',
        'dex1_xml':bigym/'bigym/envs/xmls/g1/g1_29dof_with_dex1_1.xml',
        'dex1_controller':bigym/'bigym/robots/configs/g1.py',
        'isaac_controller':robolab/'integration/wbc/manipulation.py',
        'deployed_usd':robolab/'converted/g1_gear/g1.usd'}
    deployed=ET.parse(paths['deployed_xml']).getroot();urdf=ET.parse(paths['dexterous_urdf']).getroot();dex=ET.parse(paths['dex1_xml']).getroot()
    joints=[x for x in dex.findall('.//worldbody//joint') if x.get('name') and x.get('type')!='free']
    mapping={j.get('name'):j.attrib for j in joints}
    if set(mapping)!=set(BODY+FINGERS):raise ValueError('Native Dex1 joint set differs from expected 29+4')
    for name in FINGERS:
        j=mapping[name]
        if j['type']!='slide' or [float(v) for v in j['range'].split()]!=[CLOSED,OPEN] or [float(v) for v in j['actuatorfrcrange'].split()]!=[-EFFORT,EFFORT]:raise ValueError('Native finger mechanics changed')
    compiler=dex.find('compiler');mesh_dir=paths['dex1_xml'].parent/compiler.get('meshdir','')
    resources={str((mesh_dir/x.get('file')).resolve()):sha(mesh_dir/x.get('file')) for x in dex.findall('asset/mesh')}
    dex_hand=[]
    for j in urdf.findall('joint'):
        if '_hand_' in j.get('name','') and j.get('type')!='fixed':
            dex_hand.append({'joint':j.get('name'),'type':j.get('type'),'limit':j.find('limit').attrib})
    body_changes=[]
    for side in ('left','right'):
        name=side+'_wrist_yaw_link';old=deployed.find(".//body[@name='"+name+"']");new=dex.find(".//body[@name='"+name+"']")
        body_changes.append({'body':name,'deployed_transform':old.attrib,'candidate_transform':new.attrib,
                             'deployed_inertial':old.find('inertial').attrib,'candidate_inertial':new.find('inertial').attrib})
    return {'schema_version':1,'status':'resources_verified_offline_not_physical_acceptance',
        'sources':{k:{'path':str(v.resolve()),'sha256':sha(v)} for k,v in paths.items()},'mesh_sha256':resources,
        'deployed_active_joints':len([j for j in deployed.findall('.//worldbody//joint') if j.get('type')!='free']),
        'deployed_hand_joint_explanation':'Hand revolute entries are XML comments; current deployed USD uses fixed hand links.',
        'unused_dexterous_urdf_joints':dex_hand,'candidate_joint_count':len(mapping),'finger_joints':{n:mapping[n] for n in FINGERS},
        'mechanical_changes':body_changes,'selection':'Exact BiGym2 Dex1 source, not an invented graft onto mismatched fused wrist inertia',
        'native_grasp_evidence_scope':'Historical BiGym2 hang/carry tasks only, not transferred Isaac acceptance',
        'action_contract':{'dimension':21,'first_19':'Existing RoboLab ManipAction WBC/body/arms/torso pitch','index_19':'left closure 0=open,1=closed','index_20':'right closure 0=open,1=closed',
            'finger_joint_order':list(FINGERS),'physical_target_range_m':[CLOSED,OPEN],'rate_m_s':RATE,'effort_limit_N':EFFORT,'kp_N_m':KP,'kd_N_s_m':KD},
        'blockers':['Native Dex1-to-Isaac conversion and mass/collider/joint audit','Changed wrist mechanics and body mass require independent WBC/contact validation',
            'Grasp approach IK must use converted wrist kinematics and Dex1 TCP, not fixed-hand .215 m offset',
            'No autonomous grasp controller or complete G1 task acceptance established']}

def prepare(robolab,bigym,out):
    out=Path(out).resolve()
    if out.exists():raise FileExistsError(out)
    report=inspect_sources(robolab,bigym);out.mkdir(parents=True)
    source=Path(report['sources']['dex1_xml']['path']);root=ET.parse(source).getroot()
    # Copy only native mesh dependencies; source bytes are preserved exactly.
    (out/'meshes').mkdir()
    for path,h in report['mesh_sha256'].items():
        target=out/'meshes'/Path(path).name
        if target.exists() and sha(target)!=h:raise ValueError('Duplicate mesh basename')
        shutil.copy2(path,target)
    shutil.copy2(source,out/'g1_dex1.xml')
    license_path=source.parent/'LICENSE'
    if license_path.exists():shutil.copy2(license_path,out/'SOURCE_LICENSE')
    report['prepared_mjcf']=str(out/'g1_dex1.xml');report['prepared_sha256']=sha(out/'g1_dex1.xml')
    (out/'preparation.json').write_text(json.dumps(report,indent=2))
    return report

def contact_bindings(body_paths):
    """Use actual converted rigid-body paths; original RoboLab resolves flat aliases."""
    result={}
    for side in ('left','right'):
        labels=[]
        for index in (1,2):
            body=f'{side}_dex1_finger_link_{index}';path=body_paths[body]
            if not path.startswith('/'):raise ValueError('Converted body path must be absolute')
            label=f'{side}_pad_{index}';labels.append(label)
            # Converted default prim is replaced by runtime robot prim.
            suffix='/'.join(path.strip('/').split('/')[1:])
            result[label]='{ENV_REGEX_NS}/robot/'+suffix
        result[side+'_gripper']=labels
    result['gripper']=[f'{s}_pad_{i}' for s in ('left','right') for i in (1,2)]
    return result

def grasp_score(object_id,lift_target_xyz,side='right',hold_seconds=1.):
    """Two-sided contact + lifted target hold, using upstream predicates only.

    Requires an independently audited free, gravity-enabled object. Merely
    object_grabbed (upstream any-contact semantics) cannot satisfy this score.
    """
    if side not in ('left','right'):raise ValueError('Unknown hand')
    if len(lift_target_xyz)!=3 or any(not math.isfinite(x) for x in lift_target_xyz):raise ValueError('Finite lift target required')
    if not math.isfinite(hold_seconds) or hold_seconds<=0:raise ValueError('Positive hold duration required')
    predicates={f'pad{i}':{'function':'object_in_contact','params':{'object1':object_id,'object2':f'{side}_pad_{i}'}} for i in (1,2)}
    predicates['lifted']={'function':'object_at','params':{'object':object_id,'position':lift_target_xyz,'tolerance':.02}}
    return {'implementation':'robolab.conditionals+strict-events.v1','predicates':predicates,
        'rule':{'op':'all','rules':[{'op':'event','key':'lifted'},*[{'op':'hold','key':k,'seconds':hold_seconds} for k in ('pad1','pad2','lifted')]]},
        'required_physical_gates':['free object','gravity enabled','no weld/attachment','actual positive mass','initial lift goal false','open-hand negative control'],
        'acceptance_scope':'One stationary grasp and lift, not full opening/carrying/place task'}

def make_isaac_configs(usd_path,report):
    """Experimental opt-in factory, only after audited physical model conversion."""
    usd_path=Path(usd_path).resolve()
    if report.get('status')!='converted_joint_mapping_checked' or sha(usd_path)!=report.get('usd_sha256'):raise ValueError('Audited Dex1 USD required')
    if not report.get('finger_drive_api_checked'):raise ValueError('Native finger DriveAPI audit required for implicit actuation')
    if set(report['joints'])!=set(BODY+FINGERS):raise ValueError('Converted joint mapping mismatch')
    import torch
    import isaaclab.sim as sim
    from isaaclab.actuators import ImplicitActuatorCfg
    from isaaclab.utils import configclass
    from integration.wbc.robot import G1Robot
    from integration.wbc.manipulation import ManipAction,ManipActionCfg
    robot=G1Robot().robot.copy();robot.spawn.usd_path=str(usd_path)
    robot.init_state.joint_pos.update({n:OPEN for n in FINGERS})
    robot.actuators['torque'].joint_names_expr=list(BODY)
    robot.actuators['dex1_fingers']=ImplicitActuatorCfg(joint_names_expr=list(FINGERS),stiffness=KP,damping=KD,
        effort_limit_sim=EFFORT,velocity_limit_sim=RATE,armature=.001)
    Robot=configclass(type('G1Dex1Candidate',(G1Robot,),{'robot':robot}))
    class Dex1Action(ManipAction):
        def __init__(self,cfg,env):
            self._hand_ids=None;self._hand_target=None;self._closure=None
            super().__init__(cfg,env)
            if abs(env.step_dt-.02)>1e-9:raise ValueError('Native Dex1 control contract requires 50 Hz')
            self._hand_ids,_=self._asset.find_joints(list(FINGERS),preserve_order=True)
            if len(self._hand_ids)!=4:raise ValueError('Missing physical finger joints')
            self._hand_target=self._asset.data.joint_pos[:,self._hand_ids].clone()
            self._closure=torch.zeros((1,2),device=env.device)
        @property
        def action_dim(self):return 21
        @property
        def raw_actions(self):return torch.cat((super().raw_actions,self._closure),1)
        def process_actions(self,actions):
            if actions.shape[-1]!=21 or not torch.isfinite(actions).all():raise ValueError('Finite 21-channel action required')
            closure=actions[:,19:21]
            if bool(((closure<0)|(closure>1)).any()):raise ValueError('Closure must be in [0,1]')
            super().process_actions(actions[:,:19]);self._closure[:]=closure
            desired=OPEN+(CLOSED-OPEN)*closure[:,[0,0,1,1]]
            self._hand_target+=(desired-self._hand_target).clamp(-RATE*.02,RATE*.02)
            self._hand_target.clamp_(CLOSED,OPEN)
        def apply_actions(self):
            super().apply_actions()
            self._asset.set_joint_position_target(self._hand_target,joint_ids=self._hand_ids)
        def reset(self,env_ids=None):
            super().reset(env_ids)
            if self._hand_ids is not None:
                self._hand_target=self._asset.data.default_joint_pos[:,self._hand_ids].clone()
                if self._closure is not None:self._closure.zero_()
    Action=configclass(type('Dex1ActionCfg',(ManipActionCfg,),{'class_type':Dex1Action}))
    Actions=configclass(type('G1Dex1Actions',(),{'wbc':Action()}))
    return Robot,Actions,contact_bindings(report['body_paths'])


def convert_prepared(prepared,out):
    """Call only after AppLauncher, through RoboLab run.sh and a named budget."""
    from isaacsim.core.utils.extensions import enable_extension
    enable_extension('isaacsim.asset.importer.mjcf')
    from isaaclab.sim.converters import MjcfConverter,MjcfConverterCfg
    from pxr import Usd,UsdPhysics,Gf
    prepared=Path(prepared).resolve();out=Path(out).resolve()
    report=json.loads((prepared/'preparation.json').read_text())
    if sha(prepared/'g1_dex1.xml')!=report['prepared_sha256']:raise ValueError('Prepared model changed')
    for source,h in report['mesh_sha256'].items():
        if sha(prepared/'meshes'/Path(source).name)!=h:raise ValueError('Prepared mesh changed')
    if out.exists():raise FileExistsError(out)
    converter=MjcfConverter(MjcfConverterCfg(asset_path=str(prepared/'g1_dex1.xml'),usd_dir=str(out),usd_file_name='g1.usd',
        fix_base=False,import_inertia_tensor=True,self_collision=False,make_instanceable=False,force_usd_conversion=True))
    stage=Usd.Stage.Open(converter.usd_path);default=stage.GetDefaultPrim();world=stage.GetPrimAtPath(str(default.GetPath())+'/worldBody')
    if world.IsValid():world.RemoveAPI(UsdPhysics.ArticulationRootAPI);world.SetActive(False)
    source_xml=ET.parse(prepared/'g1_dex1.xml').getroot();pelvis=source_xml.find(".//body[@name='pelvis']")
    spawn=[float(x) for x in pelvis.get('pos','0 0 0').split()]
    joints={};bodies={};errors=[]
    for prim in stage.Traverse():
        if prim.HasAPI(UsdPhysics.RigidBodyAPI):
            value=prim.GetAttribute('xformOp:translate')
            if value and value.Get() is not None:
                v=value.Get();value.Set(Gf.Vec3d(*[v[i]-spawn[i] for i in range(3)]))
            bodies[prim.GetName()]=str(prim.GetPath())
        if prim.IsA(UsdPhysics.RevoluteJoint) or prim.IsA(UsdPhysics.PrismaticJoint):
            joint=UsdPhysics.Joint(prim);kind='slide' if prim.IsA(UsdPhysics.PrismaticJoint) else 'hinge'
            specific=UsdPhysics.PrismaticJoint(prim) if kind=='slide' else UsdPhysics.RevoluteJoint(prim)
            joints[prim.GetName()]={'type':kind,'lower':specific.GetLowerLimitAttr().Get(),'upper':specific.GetUpperLimitAttr().Get()}
            for drive in ('angular','linear'):
                if prim.GetName() in BODY and prim.HasAPI(UsdPhysics.DriveAPI,drive):prim.RemoveAPI(UsdPhysics.DriveAPI,drive)
    if set(joints)!=set(BODY+FINGERS):errors.append('Converted joint set differs from source 29+4')
    for name in FINGERS:
        j=joints.get(name,{})
        if j.get('type')!='slide' or abs(j.get('lower',99)-CLOSED)>1e-6 or abs(j.get('upper',99)-OPEN)>1e-6:errors.append('Finger limit/type mismatch: '+name)
    for side in ('left','right'):
        for index in (1,2):
            if f'{side}_dex1_finger_link_{index}' not in bodies:errors.append('Missing independent finger rigid body')
    stage.GetRootLayer().Save()
    result={'status':'converted_joint_mapping_checked' if not errors else 'conversion_failed','errors':errors,
        'usd_path':str(Path(converter.usd_path).resolve()),'usd_sha256':sha(converter.usd_path),
        'joints':joints,'body_paths':bodies,'source_preparation_sha256':sha(prepared/'preparation.json'),
        'mechanical_audit_scope':'joint set, slide limits, independent finger bodies; mass/collider/material parity still needs validation',
        'physical_grasp_acceptance':False,'requires_physical_validation':True,
        'finger_drive_api_checked':all(stage.GetPrimAtPath(str(default.GetPath())+'/joints/'+n).HasAPI(UsdPhysics.DriveAPI,'linear') for n in FINGERS),
        'spawn_rebase_xyz':spawn,'removed_position_drives':'body hinges only; native finger linear drives retained'}
    (out/'dex1_conversion.json').write_text(json.dumps(result,indent=2))
    if errors:raise ValueError('Dex1 conversion audit failed: '+str(errors))
    return result



def prepare_fixture(prepared):
    """Native right Dex1 on an explicitly artificial vertical-slide test mount.

    The mount joint is robot actuation. The test object will remain a separate
    free rigid body: no attachment, weld, kinematic object or pose writes.
    """
    prepared=Path(prepared);source=ET.parse(prepared/'g1_dex1.xml').getroot()
    fixture=ET.Element('mujoco',model='dex1_contact_fixture')
    fixture.append(copy.deepcopy(source.find('compiler')))
    ET.SubElement(fixture,'option',timestep='.005',gravity='0 0 -9.81')
    fixture.append(copy.deepcopy(source.find('asset')))
    world=ET.SubElement(fixture,'worldbody');mount=ET.SubElement(world,'body',name='fixture_mount')
    ET.SubElement(mount,'geom',type='box',size='.02 .02 .01',pos='0 0 0',mass='.1')
    wrist=copy.deepcopy(source.find(".//body[@name='right_wrist_yaw_link']"));wrist.set('pos','0 0 .5')
    for joint in list(wrist.findall('joint')):wrist.remove(joint)
    ET.SubElement(wrist,'joint',name='fixture_lift',type='slide',axis='0 0 1',range='0 .15',damping='50',actuatorfrcrange='-1000 1000')
    mount.append(wrist);act=ET.SubElement(fixture,'actuator')
    ET.SubElement(act,'position',name='fixture_lift',joint='fixture_lift',kp='1000',forcerange='-1000 1000',ctrlrange='0 .15')
    for name in FINGERS[2:]:
        joint=fixture.find(".//joint[@name='"+name+"']");joint.set('damping','30');joint.set('armature','.001')
        ET.SubElement(act,'position',name=name,joint=name,kp='2000',forcerange='-20 20',ctrlrange='-.02 .0245')
    path=prepared/'dex1_fixture.xml'
    if path.exists():raise FileExistsError(path)
    ET.indent(fixture);ET.ElementTree(fixture).write(path,encoding='utf-8',xml_declaration=True)
    spec={'scope':'Native right Dex1 hand on actuated vertical-slide fixture; not full G1/WBC or user asset acceptance',
        'source_sha256':sha(prepared/'g1_dex1.xml'),'fixture_xml_sha256':sha(path),
        'native_subtree':'right_wrist_yaw_link inertial/visuals + right_dex1_base_link/finger bodies unchanged; upstream wrist hinge replaced by test lift slide',
        'action_joints':['fixture_lift',*FINGERS[2:]],'object':{'kind':'free_box','size_m':[.022,.030,.018],'mass_kg':.05,'initial_xyz_m':[.152,0,.5]},
        'support':{'size_m':[.02,.02,.10],'center_xyz_m':[.152,0,.441]},
        'positive':'close native fingers, lift slide .12 m, hold both pad contacts and lifted target >=1 s, then open and observe gravity release',
        'negative':'same reset, keep fingers open while lifting slide; no object lift',
        'forbidden':['object attachment','object state writes after reset','object gravity disable','frozen object root'],
        'score':grasp_score('test_object',[.152,0,.62]),'physics_dt':.005,'control_hz':50,'episode_seconds':5.4}
    (prepared/'fixture_spec.json').write_text(json.dumps(spec,indent=2));return spec


def convert_fixture(prepared,out):
    """Convert the native hand fixture, preserve actual collider and mass evidence."""
    from isaaclab.sim.converters import MjcfConverter,MjcfConverterCfg
    from pxr import Usd,UsdPhysics
    prepared=Path(prepared);out=Path(out)
    spec=json.loads((prepared/'fixture_spec.json').read_text())
    if sha(prepared/'dex1_fixture.xml')!=spec['fixture_xml_sha256']:raise ValueError('Fixture input changed')
    if out.exists():raise FileExistsError(out)
    converter=MjcfConverter(MjcfConverterCfg(asset_path=str(prepared/'dex1_fixture.xml'),usd_dir=str(out),usd_file_name='fixture.usd',fix_base=True,import_inertia_tensor=True,self_collision=False,make_instanceable=False,force_usd_conversion=True))
    stage=Usd.Stage.Open(converter.usd_path);joints={};bodies={};colliders=[];errors=[]
    for prim in list(stage.Traverse()):
        if prim.IsInstance():prim.SetInstanceable(False)
    for prim in stage.Traverse():
        if prim.HasAPI(UsdPhysics.RigidBodyAPI):
            bodies[prim.GetName()]=str(prim.GetPath())
        if prim.HasAPI(UsdPhysics.CollisionAPI):colliders.append(str(prim.GetPath()))
        if prim.IsA(UsdPhysics.PrismaticJoint) or prim.IsA(UsdPhysics.RevoluteJoint):
            kind='slide' if prim.IsA(UsdPhysics.PrismaticJoint) else 'hinge'
            joint=UsdPhysics.PrismaticJoint(prim) if kind=='slide' else UsdPhysics.RevoluteJoint(prim)
            joints[prim.GetName()]={'type':kind,'lower':joint.GetLowerLimitAttr().Get(),'upper':joint.GetUpperLimitAttr().Get()}
            for drive in ('linear','angular'):
                if prim.GetName() in BODY and prim.HasAPI(UsdPhysics.DriveAPI,drive):prim.RemoveAPI(UsdPhysics.DriveAPI,drive)
    if set(joints)!=set(spec['action_joints']):errors.append('Fixture joints differ from authored 3 slide joints')
    for name in FINGERS[2:]:
        j=joints.get(name,{})
        if j.get('type')!='slide' or abs(j.get('lower',99)-CLOSED)>1e-6 or abs(j.get('upper',99)-OPEN)>1e-6:errors.append('Native finger range/type mismatch')
    for i in (1,2):
        name=f'right_dex1_finger_link_{i}'
        if name not in bodies or not any(x.startswith(bodies.get(name,'__missing')+'/') for x in colliders):errors.append('Missing independent colliding finger: '+name)
    stage.GetRootLayer().Save()
    result={'status':'fixture_mapping_checked' if not errors else 'failed','errors':errors,'usd_sha256':sha(converter.usd_path),'usd_path':str(Path(converter.usd_path).resolve()),'body_paths':bodies,'joints':joints,'colliders':colliders,'source_spec_sha256':sha(prepared/'fixture_spec.json'),'physical_acceptance':False}
    (out/'fixture_conversion.json').write_text(json.dumps(result,indent=2))
    if errors:raise ValueError(str(errors))
    return result


def candidate_resources(profile):
    """Resolve a registered mechanical candidate; never accept model-written paths."""
    candidates=CANDIDATE_USD_DIRECTORIES
    if profile.get('candidate_id') not in candidates or profile.get('experimental_opt_in') is not True:
        raise ValueError('Explicit experimental native Dex1 candidate opt-in required')
    root=Path(__file__).resolve().parents[3]
    prepared=root/'workspace/robots/g1_dex1_candidate_v1'
    converted=root/'evidence/backend'/candidates[profile['candidate_id']]
    report_path=converted/'dex1_conversion.json';report=json.loads(report_path.read_text())
    preparation=json.loads((prepared/'preparation.json').read_text())
    if sha(prepared/'g1_dex1.xml')!=preparation['prepared_sha256']:raise ValueError('Frozen native Dex1 source changed')
    if sha(converted/'g1.usd')!=report['usd_sha256'] or not report.get('finger_drive_api_checked'):raise ValueError('Dex1 drive/USD audit differs')
    if sha(prepared/'preparation.json')!=report['source_preparation_sha256']:raise ValueError('Candidate preparation provenance differs')
    dependencies={str(report_path):sha(report_path),str(prepared/'g1_dex1.xml'):sha(prepared/'g1_dex1.xml'),str(prepared/'preparation.json'):sha(prepared/'preparation.json')}
    for relative,expected in report['dependencies_sha256'].items():
        path=converted/relative
        if sha(path)!=expected:raise ValueError('Dex1 USD dependency changed: '+relative)
        dependencies[str(path)]=expected
    return {'usd_path':str(converted/'g1.usd'),'xml_path':str(prepared/'g1_dex1.xml'),'report':report,
            'dependency_sha256':dependencies,'physical_validation':'isolated native right-hand contact fixture passed; whole-body variant NOT physically validated'}


if __name__=='__main__':
    import argparse
    from isaaclab.app import AppLauncher
    parser=argparse.ArgumentParser();parser.add_argument('--prepared',required=True);parser.add_argument('--out',required=True)
    AppLauncher.add_app_launcher_args(parser);args,_=parser.parse_known_args();app=AppLauncher(args).app;code=0
    try:
        output=Path(args.out);output.mkdir(parents=True,exist_ok=False)
        full=convert_prepared(args.prepared,output/'full_robot')
        fixture=convert_fixture(args.prepared,output/'fixture')
        (output/'summary.json').write_text(json.dumps({'full_robot':full,'fixture':fixture,'simulation_steps':0},indent=2))
        print('Full native Dex1 and isolated hand fixture conversion checked',flush=True)
    except Exception:
        import traceback;error=traceback.format_exc();print(error,flush=True);code=1
        output=Path(args.out);output.mkdir(parents=True,exist_ok=True);(output/'failure.json').write_text(json.dumps({'traceback':error},indent=2))
    finally:
        if code:app._app.post_quit(code)
        app.close()
    raise SystemExit(code)
