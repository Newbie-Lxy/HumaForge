"""Bounded native 107.3 probes, launched through RoboLab's locked launcher."""
import argparse
import json
import sys
import time
import traceback
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))
from isaaclab.app import AppLauncher

p = argparse.ArgumentParser()
p.add_argument("--out", type=Path, required=True)
p.add_argument("--kind", choices=["surface", "fluid"], required=True)
p.add_argument("--steps", type=int, default=480)
p.add_argument("--asset", type=Path)
p.add_argument("--video", action="store_true")
p.add_argument("--isosurface", action="store_true")
p.add_argument("--fold", action="store_true", help="Initial folded shape, a self-contact fixture, not robot folding")
p.add_argument("--tilt-fixture", action="store_true", help="Joint-driven cup fixture, not robot grasp")
p.add_argument("--float-probe", action="store_true")
p.add_argument("--dry", action="store_true", help="Negative control: disable the particle set, keep the rigid scene")
p.add_argument("--studio", action="store_true", help="Additional area lights and 960x720 camera; recorded appearance-only change")
p.add_argument("--reference-view", action="store_true", help="Front garment silhouette and pre-step image; no holding constraints")
p.add_argument("--hanger-bar", action="store_true", help="Labelled static rod supporting a crossing strap by collision, no attachment")
p.add_argument("--path-tracing", action="store_true", help="Native RTX path tracing, 32 spp; slower online camera")
p.add_argument("--appearance", type=Path, help="Scanned textile map directory; flat cloth fixture only")
p.add_argument("--support", choices=["box", "cylinder"], default="box")
p.add_argument("--bend", type=float, help="Explicit material sensitivity probe, not calibrated fabric")
p.add_argument("--dt", type=float, default=1/240)
p.add_argument("--iterations", type=int)
p.add_argument("--rest-offset", type=float)
p.add_argument("--compat-particle-cloth", action="store_true", help="Single garment reference only; never surface acceptance")
AppLauncher.add_app_launcher_args(p)
a = p.parse_args()
a.enable_cameras = a.video
a.out.mkdir(parents=True, exist_ok=False)
(a.out/"runner_source.py").write_bytes(Path(__file__).read_bytes())
launch_start = time.monotonic()
app = AppLauncher(a).app
launch_seconds = time.monotonic()-launch_start
exit_code = 0
try:
    import numpy as np
    import carb
    import isaaclab.sim as sim
    from pxr import UsdGeom, UsdPhysics, PhysxSchema, Usd, Vt
    import importlib.metadata as md
    import omni.kit.app

    versions = {"python": sys.version, "usd": Usd.GetVersion()}
    for dist in ("isaacsim", "isaaclab", "torch"):
        versions[dist] = md.version(dist)
    em = omni.kit.app.get_app().get_extension_manager()
    versions["extensions"] = {e["id"]: (e.get("version") or e.get("package", {}).get("version")
                                      or e["id"].partition("-")[2])
                              for e in em.get_extensions()
                              if any(n in e["id"] for n in ("omni.physx-", "omni.physics.tensors-", "omni.usd-"))}
    (a.out / "versions.json").write_text(json.dumps(versions, indent=2))
    render_every = round(1/(30*a.dt))
    if not np.isclose(render_every*a.dt, 1/30):
        raise ValueError("dt must divide the 30 fps sampling interval")
    s = sim.SimulationContext(sim.SimulationCfg(dt=a.dt, device=a.device, use_fabric=False))
    if a.path_tracing:
        import omni.replicator.core as rep
        rep.settings.set_render_pathtraced(samples_per_pixel=32)
    stage = s.stage
    sim.GroundPlaneCfg().func("/World/ground", sim.GroundPlaneCfg())
    cfg = (sim.CylinderCfg(radius=.15, height=.4, collision_props=sim.CollisionPropertiesCfg())
           if a.kind == "surface" and a.support == "cylinder" else
           sim.CuboidCfg(size=(.3, .4, .4) if a.kind == "surface" else (.18, .18, .4),
                         collision_props=sim.CollisionPropertiesCfg()))
    cfg.func("/World/table", cfg, translation=(0, 0, .2))
    if a.hanger_bar:
        if a.kind != "surface" or not a.reference_view:
            raise ValueError("Hanger bar requires surface reference view")
        stage.RemovePrim("/World/table")
        from scipy.spatial.transform import Rotation
        ends = [(-.25, .01, .995), (0, .01, 1.105), (.25, .01, .995)]
        segments = [(ends[0], ends[1]), (ends[1], ends[2]), (ends[2], ends[0])]
        for index, (begin, end) in enumerate(segments):
            begin, end = np.asarray(begin), np.asarray(end)
            delta = end-begin
            xyzw = Rotation.align_vectors([delta/np.linalg.norm(delta)], [[0, 0, 1]])[0].as_quat()
            bar = sim.CylinderCfg(radius=.008, height=float(np.linalg.norm(delta)),
                collision_props=sim.CollisionPropertiesCfg(),
                visual_material=sim.PreviewSurfaceCfg(diffuse_color=(.025, .025, .025), roughness=.35))
            bar.func(f"/World/ReferenceHangerBar{index}", bar, translation=tuple((begin+end)/2),
                     orientation=tuple(xyzw[[3, 0, 1, 2]]))
        (a.out/"hanger_fixture.json").write_text(json.dumps({
            "type":"static rigid triangular hanger; physical collision only", "segments":segments,
            "radius_m":.008,"attachments":[],
            "scope":"reference appearance/drape fixture, not robot grasp"}))
    if a.kind == "surface":
        from autobench.runtime.surface import SurfaceAdapter
        if a.asset and json.loads((a.asset/"manifest.json").read_text()).get("physics_engine") == "particle_cloth_reference":
            a.compat_particle_cloth = True
        if a.compat_particle_cloth:
            from autobench.runtime.particle_cloth_reference import ParticleClothReference as SurfaceAdapter
        points = np.array([[x, y, 0] for y in np.linspace(-.3, .3, 25)
                           for x in np.linspace(-.3, .3, 25)], np.float32)
        faces = []
        for j in range(24):
            for i in range(24):
                k = j*25+i
                faces.extend([[k, k+1, k+26], [k, k+26, k+25]])
        material = None
        if a.bend is not None:
            if not np.isfinite(a.bend) or a.bend <= 0:
                raise ValueError("Bending coefficient must be finite and positive")
            material = json.loads((a.asset/"manifest.json").read_text())["surface_material"] if a.asset else {}
            material["surface_bend_stiffness"] = a.bend
        solver = {}
        if a.iterations: solver["iterations"] = a.iterations
        if a.rest_offset: solver["rest_offset"] = a.rest_offset
        adapter = SurfaceAdapter(s, asset=a.asset, points=points, faces=faces, position=(0, 0, .85),
                                 material=material, solver=solver)
        if a.appearance:
            from autobench.runtime.fabric_appearance import apply_scanned_fabric
            appearance = apply_scanned_fabric(adapter, a.appearance)
            (a.out/"appearance_provenance.json").write_text(json.dumps(appearance, indent=2))
        if a.fold:
            folded = adapter.initial.copy()
            mid = float(np.median(folded[:, 0]))
            # Isometric U bend with a resolved curved turn, instead of the old
            # discontinuous 12 mm jump at the middle row.
            radius = .016
            x = folded[:, 0]-mid
            angle = np.clip(x/radius, 0., np.pi)
            folded[:, 0] = mid+np.where(x < 0, x,
                np.where(x <= np.pi*radius, radius*np.sin(angle), -(x-np.pi*radius)))
            folded[:, 2] += np.where(x < 0, 0.,
                np.where(x <= np.pi*radius, radius*(1-np.cos(angle)), 2*radius))
            adapter.initial = folded
            adapter.mesh.GetPointsAttr().Set(Vt.Vec3fArray.FromNumpy(folded))
    else:
        from autobench.runtime.fluid import FluidAdapter
        adapter = FluidAdapter(s, position=(0, 0, .65 if a.tilt_fixture else .42),
                               receiver_position=(0, -.24, .42), isosurface=a.isosurface, asset=a.asset)
        if a.dry:
            PhysxSchema.PhysxParticleAPI(adapter.instancer.GetPrim()).CreateParticleEnabledAttr(False)
        if a.float_probe:
            # A sphere removes the corner-contact ambiguity of a tilted cube.
            cube = sim.SphereCfg(radius=.0125,
                rigid_props=sim.RigidBodyPropertiesCfg(),
                mass_props=sim.MassPropertiesCfg(mass=100.*4*np.pi/3*.0125**3),
                collision_props=sim.CollisionPropertiesCfg(contact_offset=.002, rest_offset=0.),
                visual_material=sim.PreviewSurfaceCfg(diffuse_color=(.9, .3, .04)))
            cube.func("/World/FloatProbe", cube, translation=(0, 0, .57))
        if a.tilt_fixture:
            from pxr import Gf
            joint = UsdPhysics.RevoluteJoint.Define(stage, "/World/CupTiltFixture")
            joint.CreateBody1Rel().SetTargets([adapter.cup_path])
            joint.CreateAxisAttr("X")
            joint.CreateLocalPos0Attr(Gf.Vec3f(*adapter.position))
            joint.CreateLowerLimitAttr(-120.)
            joint.CreateUpperLimitAttr(120.)
            drive = UsdPhysics.DriveAPI.Apply(joint.GetPrim(), "angular")
            drive.CreateTypeAttr("force")
            drive.CreateStiffnessAttr(500.)
            drive.CreateDampingAttr(50.)
            drive.CreateMaxForceAttr(100.)
            drive.CreateTargetPositionAttr(0.)
    camera = None
    if a.video:
        from isaaclab.sensors import Camera, CameraCfg
        import torch
        from PIL import Image
        import imageio.v2 as imageio
        light = sim.DomeLightCfg(intensity=600. if a.studio else 1200.)
        light.func("/World/light", light)
        if a.studio:
            from pxr import UsdLux, Gf
            for name, pos, rotation, intensity, size in (
                    ("key", (.2, -.3, 1.7), (20., 15., 0.), 1600., (.6, .25)),
                    ("rim", (-.4, .4, 1.4), (-25., -20., 0.), 1200., (.25, .7))):
                area = UsdLux.RectLight.Define(stage, "/World/"+name)
                area.CreateIntensityAttr(intensity)
                area.CreateWidthAttr(size[0])
                area.CreateHeightAttr(size[1])
                area.AddTranslateOp().Set(Gf.Vec3d(*pos))
                area.AddRotateXYZOp().Set(Gf.Vec3f(*rotation))
        camera = Camera(CameraCfg(prim_path="/World/inspection_camera",
            width=960 if a.studio else 640, height=720 if a.studio else 480, data_types=["rgb"],
            spawn=sim.PinholeCameraCfg(focal_length=24., clipping_range=(.01, 30.))))
    stage.GetRootLayer().Export(str(a.out / "initial.usda"))
    adapter.export_asset(a.out/"asset.usda")
    start = time.monotonic()
    s.reset()
    adapter.initialize()
    if a.kind == "surface" and a.fold and adapter.shell:
        # The native cooking source is the unstrained midsurface. Apply this
        # explicitly labelled folded initial fixture once, before stepping.
        adapter.reset()
    frames = []
    if camera:
        target = (0, 0, .47)
        eye = (.8, -1.1, 1.) if a.kind == "surface" else (.18, -.22, 1.05)
        if a.kind == "fluid" and a.tilt_fixture:
            target, eye = (0, -.12, .55), (.42, -.65, 1.12)
        if a.reference_view:
            target, eye = (0, 0, .82), (.12, -1.75, 1.02)
        camera.set_world_poses_from_view(torch.tensor([eye], device=a.device),
                                         torch.tensor([target], device=a.device))
        if a.reference_view:
            for _ in range(8):
                s.render()
            camera.update(1/30, force_recompute=True)
            Image.fromarray(camera.data.output["rgb"][0, :, :, :3].cpu().numpy()).save(a.out/"reference_initial.png")
    init = adapter.read()
    states, velocities, samples = [init["positions"]], [init["velocities"]], []
    physics_wall = readback_wall = render_wall = 0.
    for i in range(a.steps):
        if a.kind == "fluid" and a.tilt_fixture:
            t = i*a.dt
            angle = min(105., max(0., t-.6)*70.) if t < 2.8 else max(0., 105.-(t-2.8)*100.)
            drive.GetTargetPositionAttr().Set(angle)
        tick = time.monotonic()
        s.step(render=False)
        physics_wall += time.monotonic()-tick
        if (i+1) % render_every == 0:
            tick = time.monotonic()
            state = adapter.read()
            readback_wall += time.monotonic()-tick
            states.append(state["positions"])
            velocities.append(state["velocities"])
            if camera:
                tick = time.monotonic()
                s.render()
                camera.update(1/30, force_recompute=True)
                frames.append(camera.data.output["rgb"][0, :, :, :3].cpu().numpy().copy())
                render_wall += time.monotonic()-tick
            samples.append({"step": i+1, "min_z": float(state["positions"][:, 2].min()),
                            "max_z": float(state["positions"][:, 2].max()),
                            "max_speed": float(np.linalg.norm(state["velocities"], axis=1).max()),
                            **{k: state[k] for k in ("source_mass", "target_mass", "outside_mass", "missing_mass") if k in state}})
            if a.float_probe:
                pose = UsdGeom.XformCache().GetLocalToWorldTransform(stage.GetPrimAtPath("/World/FloatProbe"))
                samples[-1]["floating_body_position"] = list(pose.ExtractTranslation())
            if len(samples) % 30 == 0:
                (a.out/"progress.json").write_text(json.dumps({
                    "completed_physics_steps": i+1, "simulation_seconds": (i+1)*a.dt,
                    "wall_seconds": time.monotonic()-start, "last_sample": samples[-1]}))
                np.savez_compressed(a.out/"latest_state.npz", positions=state["positions"],
                                    velocities=state["velocities"])
    final = adapter.read()
    if a.kind == "fluid":
        live_water_meshes = {str(prim.GetPath()): len(UsdGeom.Mesh(prim).GetPointsAttr().Get() or [])
                             for prim in stage.Traverse()
                             if prim.IsA(UsdGeom.Mesh) and str(prim.GetPath()).startswith(adapter.path+"System/")}
        from pxr import UsdShade
        (a.out/"liquid_render_diagnostics.json").write_text(json.dumps({
            "mass_kg": final["total_mass"], "particle_mass_kg": adapter.mass,
            "meshes": {str(prim.GetPath()): {
                "count": len(UsdGeom.Mesh(prim).GetPointsAttr().Get() or []),
                "bounds": [np.asarray(UsdGeom.Mesh(prim).GetPointsAttr().Get()).min(0).tolist(),
                           np.asarray(UsdGeom.Mesh(prim).GetPointsAttr().Get()).max(0).tolist()],
                "material": str(UsdShade.MaterialBindingAPI(prim).ComputeBoundMaterial()[0].GetPath())}
                for prim in stage.Traverse() if prim.IsA(UsdGeom.Mesh)
                and str(prim.GetPath()).startswith(adapter.path+"System/")}
        }, indent=2))
    stage.GetRootLayer().Export(str(a.out/"final.usda"))
    np.savez_compressed(a.out / "states.npz", positions=states, velocities=velocities,
                        faces=adapter.faces if a.kind == "surface" else np.zeros((0, 3), dtype=int))
    if frames:
        imageio.mimsave(a.out / "simulation.mp4", frames, fps=30)
        Image.fromarray(frames[0]).save(a.out / "first.png")
        Image.fromarray(frames[-1]).save(a.out / "last.png")
        if a.kind == "surface":
            center = final["positions"].mean(0)
            camera.set_world_poses_from_view(
                torch.as_tensor([center+[.45, -.6, .4]], device=a.device, dtype=torch.float32),
                torch.as_tensor([center], device=a.device, dtype=torch.float32))
            for _ in range(3):
                s.render()
            camera.update(1/30, force_recompute=True)
            Image.fromarray(camera.data.output["rgb"][0, :, :, :3].cpu().numpy()).save(a.out/"close.png")
            detail = final["positions"][np.argmin(
                np.linalg.norm(final["positions"]-np.array([.15, -.2, .41]), axis=1))]
            camera.set_world_poses_from_view(
                torch.as_tensor(np.array([detail+[.18, -.25, .18]]), device=a.device, dtype=torch.float32),
                torch.as_tensor(np.array([detail]), device=a.device, dtype=torch.float32))
            for _ in range(3):
                s.render()
            camera.update(1/30, force_recompute=True)
            Image.fromarray(camera.data.output["rgb"][0, :, :, :3].cpu().numpy()).save(a.out/"detail.png")
    checks = {"finite": bool(np.isfinite(states).all()),
              "motion_matches_enabled_state": (float(np.max(np.abs(final["positions"]-init["positions"]))) < 1.e-6
                       if a.dry else float(np.max(np.abs(final["positions"]-init["positions"]))) > .02),
              "above_floor": bool(final["positions"][:, 2].min() > -.01)}
    if a.kind == "surface":
        if adapter.shell:
            s.render()
            visual = adapter.visual_positions()
            n = len(final["positions"])
            np.savez_compressed(a.out/"native_skin_state.npz", skin=visual,
                                physics_before_render=final["positions"],
                                physics_after_render=adapter.read()["positions"],
                                bind_skin=adapter.shell_initial, bind_physics=adapter.initial)
            midpoint_error = float(np.max(np.linalg.norm(
                (visual[:n]+visual[n:])/2-final["positions"], axis=1)))
            visual_matches = midpoint_error < .002
            (a.out/"native_skinning_check.json").write_text(json.dumps({
                "read_source": "usdrt Fabric native skinned control mesh before graphics subdivision",
                "max_skin_midpoint_to_simulation_node_m": midpoint_error,
                "physical_thickness_m": adapter.material["surface_thickness"],
                "render_shell_thickness_m": adapter.material["surface_thickness"],
                "render_shell_local_clearance": adapter.shell_thickness,
                "runtime_visual_point_writes": False}, indent=2))
        else:
            usd = np.asarray(adapter.mesh.GetPointsAttr().Get())
            visual_matches = bool(np.max(np.abs(usd-final["positions"])) < 1.e-5)
        checks.update(deforms=bool(np.ptp(final["positions"][:, 2]) > .05),
                      table_contact=bool(np.any(final["positions"][:, 2] > .39)),
                      visual_matches_tensor=visual_matches)
        if a.hanger_bar:
            checks.pop("table_contact")
            distances = []
            for begin, end in segments:
                begin, end = np.asarray(begin), np.asarray(end)
                edge = end-begin
                t = np.clip((final["positions"]-begin)@edge/np.dot(edge, edge), 0, 1)
                distances.append(np.linalg.norm(final["positions"]-begin-t[:, None]*edge, axis=1))
            checks["hanger_geometric_support"] = bool(min(d.min() for d in distances) < .014
                                                      and final["positions"][:, 2].min() > .10)
        adapter.reset()
        reset_nodes = adapter.read()
        checks["nodal_reset_readback"] = bool(np.max(np.abs(reset_nodes["positions"]-adapter.initial)) < 1.e-5)
        checks["nodal_reset_zero_velocity"] = bool(np.max(np.abs(reset_nodes["velocities"])) < 1.e-5)
    else:
        if a.isosurface:
            checks["isosurface_has_live_triangles"] = any(n > 3 for n in live_water_meshes.values())
        reset_start = time.monotonic()
        if a.tilt_fixture:
            drive.GetTargetPositionAttr().Set(0.)
        adapter.reset()
        reset_state = adapter.read()
        checks["initial_reset"] = bool(np.max(np.abs(reset_state["positions"]-init["positions"])) < .001)
    result = dict(pass_basic=all(checks.values()), checks=checks, samples=samples,
                  steps=a.steps, dt=a.dt, wall_seconds=time.monotonic()-start,
                  physics_scene=str(s.get_physics_context().prim_path),
                  fixture=("static triangular hanger; collision support, no attachment; no table" if a.hanger_bar else
                           "native joint-driven cup; not robot grasp" if a.tilt_fixture else "gravity/contact"),
                  isosurface=a.isosurface, normal_gravity=True,
                  reset_seconds=time.monotonic()-reset_start if a.kind == "fluid" else None,
                  launch_seconds=launch_seconds, physics_step_seconds=physics_wall,
                  support=a.support, bend_override=a.bend,
                  dry_negative_control=a.dry,
                  float_probe_shape="sphere radius 12.5 mm, density 100 kg/m3" if a.float_probe else None,
                  studio_appearance_only=a.studio,
                  path_tracing_32spp=a.path_tracing,
                  physics_route=("legacy_particle_cloth_reference_only" if a.compat_particle_cloth
                                 else "native_surface" if a.kind == "surface" else "native_gpu_pbd_fluid"),
                  readback_seconds=readback_wall, render_seconds=render_wall,
                  limitations=["Basic probe only; no robot interaction or self-contact acceptance"])
    import os
    import subprocess
    import torch
    result["torch_peak_allocated_bytes"] = torch.cuda.max_memory_allocated()
    result["process_gpu_memory_rows"] = [
        row for row in subprocess.check_output(
            ["nvidia-smi", "--query-compute-apps=pid,used_memory,gpu_uuid", "--format=csv,noheader,nounits"],
            text=True).splitlines() if row.split(",")[0].strip() == str(os.getpid())]
    result["physics_scenes"] = [str(prim.GetPath()) for prim in stage.Traverse() if prim.IsA(UsdPhysics.Scene)]
    result["gpu_dynamics"] = PhysxSchema.PhysxSceneAPI(
        stage.GetPrimAtPath(s.get_physics_context().prim_path)).GetEnableGPUDynamicsAttr().Get()
    parameter_paths = [str(s.get_physics_context().prim_path), adapter.path+"Material",
                       adapter.path if a.kind == "surface" else adapter.path+"System"]
    if a.kind == "surface" and adapter.shell:
        parameter_paths.append(str(adapter.mesh.GetPath()))
    if a.compat_particle_cloth:
        parameter_paths += [adapter.path+"CompatibilityMaterial", adapter.path+"CompatibilitySystem"]
    result["effective_scalar_attributes"] = {
        path: {attr.GetName(): (str(attr.Get()) if type(attr.Get()) is float and not np.isfinite(attr.Get())
                               else attr.Get()) for attr in stage.GetPrimAtPath(path).GetAttributes()
               if type(attr.Get()) in (bool, int, float, str)}
        for path in parameter_paths}
    result["output_bytes_before_report"] = sum(f.stat().st_size for f in a.out.rglob("*") if f.is_file())
    if a.kind == "fluid":
        result["render_state"] = {
            "system_schemas": adapter.system.GetPrim().GetAppliedSchemas(),
            "enabled_attributes": {attr.GetName(): str(attr.Get()) for attr in adapter.system.GetPrim().GetAttributes()
                                   if "enabled" in attr.GetName().lower()},
            "water_mesh_vertex_counts_before_reset": live_water_meshes,
            "read_source": adapter.read_source, "smoothing": adapter.smoothing}
    (a.out / "result.json").write_text(json.dumps(result, indent=2))
    exit_code = 0 if result["pass_basic"] else 2
    print(json.dumps(result), flush=True)
except Exception:
    exit_code = 1
    (a.out / "failure.txt").write_text(traceback.format_exc())
    traceback.print_exc()
finally:
    from isaaclab.sim import SimulationContext
    current = SimulationContext.instance()
    if current is not None:
        current._disable_app_control_on_stop_handle = True
        current.clear_all_callbacks()
    if exit_code:
        app._app.post_quit(exit_code)
    app.close()
raise SystemExit(exit_code)
