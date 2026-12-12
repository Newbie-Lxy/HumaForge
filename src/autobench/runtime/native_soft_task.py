"""RoboLab manager environment for native surface/fluid interaction diagnostics.

The full audited G1 Dex1 is base-fixed for local manipulation tests. All joints
are driven by RoboLab's joint position action. Only the explicit sleeve-support
diagnostic uses a native rim attachment; grasp tests have no object attachment.
This is an explicit diagnostic task, not a replacement for storage scoring.
"""
from pathlib import Path
import numpy as np


def create(kind, asset=None, device="cuda:0", seed=19, isosurface=False, mode="grasp_fold",
           sleeve_fixture=None, receiver=None, close_camera=False, physics_hz=240, surface_solver=None):
    # Reliable particle USD synchronization selects the CPU tensor backend in
    # this version. Keep manager/action tensors on CPU; GPU PBD still runs in
    # the same scene, enabled explicitly below before physics initialization.
    if kind == "fluid":
        device = "cpu"
    if physics_hz not in (240, 480, 960):
        raise ValueError("Diagnostic physics_hz must be 240, 480 or 960; actions/camera stay 30 Hz")
    import torch
    import isaaclab.sim as sim
    import isaaclab.envs.mdp as mdp
    from isaaclab.assets import AssetBaseCfg
    from isaaclab.actuators import ImplicitActuatorCfg
    from isaaclab.sensors import CameraCfg
    from isaaclab.utils import configclass
    from isaaclab.managers import ObservationGroupCfg, ObservationTermCfg, TerminationTermCfg
    from robolab.core.task.task import Task
    from robolab.core.environments.config import generate_scene_env_cfg, generate_task_env_cfg
    from robolab.core.environments.runtime import create_env
    from robolab.core.observations.observation_utils import generate_obs_cfg
    from .g1_dex1 import candidate_resources, make_isaac_configs, FINGERS

    resources = candidate_resources({"candidate_id": "bigym_g1_dex1_v2", "experimental_opt_in": True})
    import xml.etree.ElementTree as ET
    native_efforts = {joint.attrib["name"]: max(abs(float(x)) for x in joint.attrib["actuatorfrcrange"].split())
                     for joint in ET.parse(resources["xml_path"]).getroot().iter("joint")
                     if "name" in joint.attrib and "actuatorfrcrange" in joint.attrib}
    RobotBase, _, contacts = make_isaac_configs(resources["usd_path"], resources["report"])
    robot = RobotBase().robot
    robot.init_state.pos = (0, 0, .8)
    robot.spawn.articulation_props.fix_root_link = True
    sleeve_config = None
    if sleeve_fixture is not None:
        import json
        if kind != "surface" or mode != "sleeve":
            raise ValueError("Sleeve fixture only applies to the sleeve diagnostic")
        sleeve_config = json.loads(Path(sleeve_fixture).read_text())
        robot.init_state.joint_pos = sleeve_config["robot_joint_positions"]
    if mode in ("edge_pinch", "garment_pinch"):
        # Local contact diagnostic: a small positive initial pad gap allows
        # closing on the hanging edge before it falls away. No cloth constraint.
        for name in FINGERS:
            if name.startswith("right_"):
                robot.init_state.joint_pos[name] = -.016
    # The WBC source USD has no body drives. Add native implicit drives in
    # this diagnostic scene: explicit high-gain PD is unstable for light
    # wrist inertias at 240 Hz. Original WBC assets/config remain untouched.
    original_spawn = robot.spawn.func
    def spawn_driven_robot(prim_path, cfg, translation=None, orientation=None, **kwargs):
        from pxr import Usd, UsdPhysics
        prim = original_spawn(prim_path, cfg, translation=translation, orientation=orientation, **kwargs)
        for child in Usd.PrimRange(prim):
            if child.IsA(UsdPhysics.RevoluteJoint):
                drive = UsdPhysics.DriveAPI.Apply(child, "angular")
                drive.CreateTypeAttr("force")
                drive.CreateStiffnessAttr(400.)
                drive.CreateDampingAttr(30.)
                drive.CreateMaxForceAttr(native_efforts[child.GetName()])
        return prim
    robot.spawn.func = spawn_driven_robot
    robot.actuators["torque"] = ImplicitActuatorCfg(
        joint_names_expr=[n for n in resources["report"]["joints"] if n not in FINGERS],
        stiffness=400., damping=30.,
        effort_limit_sim={n: native_efforts[n] for n in resources["report"]["joints"] if n not in FINGERS},
        velocity_limit_sim=2.)
    Robot = configclass(type("NativeSoftG1", (RobotBase,), {"robot": robot}))

    def spawn_asset(prim_path, cfg, translation=None, orientation=None):
        simulation = sim.SimulationContext.instance()
        if kind == "surface":
            from .surface import SurfaceAdapter
            if asset is not None:
                import json
                manifest = json.loads((Path(asset)/"manifest.json").read_text())
                if manifest.get("physics_engine") == "particle_cloth_reference":
                    from .particle_cloth_reference import ParticleClothReference as SurfaceAdapter
            from autobench.providers.cloth import rectangle
            points, faces, _, _ = rectangle(dict(length_m=.3, width_m=.24, spacing_m=.012))
            placement, rotation = (.35, -.25, 1.), None
            if mode == "garment_play":
                from scipy.spatial.transform import Rotation
                # Lay the sewn, hollow garment horizontally above the table.
                # This is one rigid initialization; gravity performs the drape.
                rotation = Rotation.from_euler("xz", [90, 90], degrees=True).as_matrix()
                placement = (.58, -.28, 1.08)
            if mode == "sleeve":
                import json
                from scipy.spatial.transform import Rotation
                mesh = np.load(Path(asset)/"mesh.npz")
                loops = json.loads((Path(asset)/"semantics.json").read_text())["boundary_loops"]
                c0, c1 = (mesh["initial"][loop].mean(0) for loop in loops)
                axis = (c1-c0)/np.linalg.norm(c1-c0)
                rotation = Rotation.align_vectors([[1., 0., 0.]], [axis])[0].as_matrix()
                cuff = sleeve_config["cuff_position_m"] if sleeve_config else [.42, -.24, .96]
                placement = np.asarray(cuff)-rotation@c0
            adapter = SurfaceAdapter(simulation, asset=asset, points=points, faces=faces,
                                     path="/World/TaskCloth", position=placement, rotation=rotation,
                                     solver=({"iterations":64, **(surface_solver or {})}
                                             if mode=="garment_play" else surface_solver))
            if mode == "sleeve":
                from pxr import UsdGeom, UsdPhysics, Gf, Sdf
                from omni.physx.scripts import deformableUtils
                holder_path = "/World/SleeveSupport"
                holder = UsdGeom.Xform.Define(simulation.stage, holder_path)
                UsdPhysics.RigidBodyAPI.Apply(holder.GetPrim()).CreateKinematicEnabledAttr(True)
                boundary = sleeve_config["held_boundary"] if sleeve_config else 1
                for i, point in enumerate(adapter.initial[loops[boundary]]):
                    sphere = UsdGeom.Sphere.Define(simulation.stage, holder_path+f"/Rim_{i}")
                    sphere.CreateRadiusAttr(.006)
                    sphere.AddTranslateOp().Set(Gf.Vec3d(*map(float, point)))
                    sphere.CreateDisplayColorAttr([(.4, .4, .4)])
                    UsdPhysics.CollisionAPI.Apply(sphere.GetPrim())
                attachment = "/World/SleeveSupportAttachment"
                if not deformableUtils.create_auto_deformable_attachment(
                        simulation.stage, Sdf.Path(attachment), Sdf.Path(adapter.path), Sdf.Path(holder_path)):
                    raise RuntimeError("Native sleeve support attachment creation failed")
                if not deformableUtils.get_physx_attachment_private_interface().update_auto_deformable_attachment(attachment):
                    raise RuntimeError("Native sleeve support attachment cooking failed")
        else:
            from .fluid import FluidAdapter
            simulation.get_physics_context().enable_gpu_dynamics(True)
            simulation.get_physics_context().set_broadphase_type("GPU")
            adapter = FluidAdapter(simulation, position=(.5, -.25, .805),
                                   isosurface=isosurface, asset=asset, receiver=receiver)
            # Author the initial cup with its handle facing the approaching
            # hand. The former +X handle required the fingers to pass through
            # the cup body before reaching the grip.
            from pxr import UsdGeom
            UsdGeom.Xformable(simulation.stage.GetPrimAtPath(adapter.cup_path)).AddRotateZOp().Set(180.)
            adapter.cup_grasp_offset = np.array([-.12, 0., .085])
        simulation._autobench_soft = adapter
        prim = simulation.stage.GetPrimAtPath(adapter.path)
        sim.standardize_xform_ops(prim)
        return prim

    @configclass
    class Scene:
        ground = AssetBaseCfg(prim_path="/World/ground", spawn=sim.GroundPlaneCfg())
        table = AssetBaseCfg(prim_path="/World/table",
            spawn=sim.CuboidCfg(size=(1., 1.05, .04) if mode=="garment_play" else (.6, .6, .04),
                               collision_props=sim.CollisionPropertiesCfg(),
                               visual_material=sim.PreviewSurfaceCfg(diffuse_color=(.24, .22, .2))),
            init_state=AssetBaseCfg.InitialStateCfg(pos=(.45, -.35, .43 if mode in ("edge_pinch", "garment_pinch") else .78)))
        soft = AssetBaseCfg(prim_path="/World/TaskCloth" if kind == "surface" else "/World/Water",
                           spawn=sim.UsdFileCfg(usd_path="", func=spawn_asset))

    @configclass
    class Cameras:
        inspection_camera = CameraCfg(prim_path="/World/inspection_camera",
            width=960 if close_camera else 640, height=720 if close_camera else 480,
            data_types=["rgb"], spawn=sim.PinholeCameraCfg(focal_length=20., clipping_range=(.01, 30.)))

    @configclass
    class Lights:
        dome = AssetBaseCfg(prim_path="/World/light", spawn=sim.DomeLightCfg(intensity=1200.))

    @configclass
    class Actions:
        joints = mdp.JointPositionActionCfg(asset_name="robot", joint_names=[".*"], use_default_offset=False)

    @configclass
    class Terms:
        time_out = TerminationTermCfg(func=mdp.time_out, time_out=True)

    @configclass
    class Proprio(ObservationGroupCfg):
        q = ObservationTermCfg(func=mdp.joint_pos)
        dq = ObservationTermCfg(func=mdp.joint_vel)
        def __post_init__(self):
            self.enable_corruption = False
            self.concatenate_terms = False

    task = type("NativeSoftDiagnostic", (Task,), dict(scene=Scene, terminations=Terms,
        instruction=("Native G1 sleeve diagnostic; fixed robot base, sleeve rim attached to a rigid support"
                     if mode == "sleeve" else
                     "Native G1 physical contact diagnostic; fixed base, no object attachment"),
        contact_object_list=[], subtasks=None, episode_length_s=30.))
    scene = generate_scene_env_cfg(task, Robot, camera_cfg=[Cameras], lighting_cfg=Lights, background_cfg=None)
    observations = generate_obs_cfg({"proprio": Proprio()})()
    cfg = generate_task_env_cfg(task, scene, observations, Actions(), contacts, dt=1/physics_hz,
                               render_interval=physics_hz//30, decimation=physics_hz//30, seed=seed,
                               num_envs=1, ee_recorder_bodies={})()
    cfg.sim.device = device
    cfg.sim.use_fabric = False
    cfg.task_attributes = ["native_soft", "diagnostic", "fixed_base"]
    cfg._task_attributes = cfg.task_attributes
    env, cfg = create_env(cfg, device=device, seed=seed, num_envs=1, use_fabric=False)
    env.reset()
    adapter = env.sim._autobench_soft
    env._autobench_native_efforts = native_efforts
    env._autobench_sleeve_fixture = sleeve_config
    adapter.initialize()
    return env, adapter
