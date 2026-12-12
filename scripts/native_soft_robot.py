"""G1 joint-driven native soft-body probe using RoboLab managers and camera."""
import argparse
import json
import sys
import time
import traceback
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT/"src"))
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'third_party/robolab'))
from isaaclab.app import AppLauncher
p = argparse.ArgumentParser()
p.add_argument("--kind", choices=["surface", "fluid"], required=True)
p.add_argument("--out", type=Path, required=True)
p.add_argument("--asset", type=Path)
p.add_argument("--negative", action="store_true")
p.add_argument("--frames", type=int, default=180)
p.add_argument("--mode", choices=["grasp_fold", "sleeve", "edge_pinch", "garment_pinch", "garment_play"], default="grasp_fold")
p.add_argument("--isosurface", action="store_true")
p.add_argument("--path-tracing", action="store_true")
p.add_argument("--open-hand", action="store_true", help="Contact-enabled negative control for actual finger grasp")
p.add_argument("--grip-region", choices=["cuff", "hem"], default="cuff")
p.add_argument("--sleeve-fixture", type=Path)
p.add_argument("--receiver", choices=["tray", "bowl", "cylinder"])
p.add_argument("--close-camera", action="store_true")
p.add_argument("--slow-pour", action="store_true")
p.add_argument("--motion", type=Path, help="Recorded Cartesian fingertip waypoints; executed through physical joint control")
AppLauncher.add_app_launcher_args(p)
a = p.parse_args()
a.enable_cameras = True
a.out.mkdir(parents=True, exist_ok=False)
motion = json.loads(a.motion.read_text()) if a.motion else None
if motion:
    (a.out/"motion.json").write_text(json.dumps(motion, indent=2))
(a.out/"runner_source.py").write_bytes(Path(__file__).read_bytes())
launch_start = time.monotonic()
app = AppLauncher(a).app
app_launch_seconds = time.monotonic()-launch_start
exit_code = 0
try:
    import numpy as np
    import torch
    import imageio.v2 as imageio
    from PIL import Image
    from pxr import UsdPhysics, UsdGeom
    from robolab.constants import set_output_dir
    set_output_dir(str(a.out/"native"))
    from autobench.runtime.native_soft_task import create
    physics_hz = (motion or {}).get("physics_hz", 240)
    env, soft = create(a.kind, a.asset, device=a.device, mode=a.mode, isosurface=a.isosurface,
                       sleeve_fixture=a.sleeve_fixture, receiver=a.receiver, close_camera=a.close_camera,
                       physics_hz=physics_hz, surface_solver=(motion or {}).get("surface_solver"))
    if a.sleeve_fixture:
        (a.out/"sleeve_fixture.json").write_bytes(a.sleeve_fixture.read_bytes())
    if a.path_tracing:
        import omni.replicator.core as rep
        rep.settings.set_render_pathtraced(samples_per_pixel=32)
    a.device = env.device
    robot = env.scene["robot"]
    camera = env.scene["inspection_camera"]
    wrist = robot.body_names.index("right_wrist_yaw_link")
    initial_wrist = robot.data.body_pos_w[0, wrist].clone()
    initial_wrist_quat = robot.data.body_quat_w[0, wrist].clone()
    (a.out/"robot_initial.json").write_text(json.dumps({
        "right_wrist": initial_wrist.cpu().tolist(), "joint_names": robot.joint_names,
        "fixed_base": robot.is_fixed_base, "physics_scene": str(env.sim.get_physics_context().prim_path),
        "body_positions": dict(zip(robot.body_names, robot.data.body_pos_w[0].cpu().tolist())),
        "body_orientations_wxyz": dict(zip(robot.body_names, robot.data.body_quat_w[0].cpu().tolist())),
        "native_effort_limits_nm_or_n": env._autobench_native_efforts,
        "physics_scenes": [str(prim.GetPath()) for prim in env.sim.stage.Traverse()
                           if prim.IsA(UsdPhysics.Scene)],
        "right_hand_forearm_colliders": [str(prim.GetPath()) for prim in env.sim.stage.Traverse()
            if prim.HasAPI(UsdPhysics.CollisionAPI) and "/robot/" in str(prim.GetPath())
            and any(name in str(prim.GetPath()) for name in ("right_dex1", "right_wrist", "right_elbow"))],
        "kind": a.kind}, indent=2))
    if a.kind == "surface" and a.mode not in ("sleeve", "garment_play"):
        pts = soft.initial.copy()
        if a.mode in ("edge_pinch", "garment_pinch"):
            from scipy.spatial.transform import Rotation
            q = robot.data.body_quat_w[0, wrist].cpu().numpy()
            R = Rotation.from_quat(q[[1, 2, 3, 0]]).as_matrix()
            if a.mode == "edge_pinch":
                if np.ptp(pts[:, 2]) > 1.e-5:
                    raise ValueError("Edge-pinch fixture accepts a flat cloth, not a flattened garment")
                xy = pts[:, :2]-pts[:, :2].min(0)
                local = np.column_stack([.152+xy[:, 0], np.zeros(len(xy)), .006-xy[:, 1]])
            else:
                if soft.manifest.get("category") != "shirt":
                    raise ValueError("Garment pinch requires a shirt with audited opening boundaries")
                loops = json.loads((a.asset/"semantics.json").read_text())["boundary_loops"]
                axis = 2 if a.grip_region == "hem" else 0
                rim = np.asarray(min(loops, key=lambda loop: float(pts[loop, axis].mean())))
                candidates = rim[pts[rim, 0] <= pts[rim, 0].min()+.015]
                anchor = candidates[np.argmax(pts[candidates, 1])]
                adjacent = pts[soft.faces[(soft.faces == anchor).any(axis=1)]]
                normal = np.cross(adjacent[:, 1]-adjacent[:, 0], adjacent[:, 2]-adjacent[:, 0]).sum(0)
                normal /= np.linalg.norm(normal)
                if normal[1] < 0:
                    normal *= -1
                garment_rotation = Rotation.align_vectors([[0., 1., 0.]], [normal])[0].as_matrix()
                if a.grip_region == "hem":
                    garment_rotation = np.diag([1., -1., -1.])@garment_rotation
                # Only a rigid initial placement; do not flatten the garment or
                # write any nodes after initialization.
                local = (pts-pts[anchor])@garment_rotation.T+[.152, 0., 0.]
                (a.out/"asset_placement.json").write_text(json.dumps({
                    "method": "Rigid boundary placement with local cloth tangent plane aligned to open pads",
                    "grip_region": a.grip_region,
                    "anchor_vertex": int(anchor), "garment_rotation": garment_rotation.tolist(),
                    "runtime_cloth_pose_writes": False}, indent=2))
            pts = local@R.T+initial_wrist.cpu().numpy()
        else:
            pts -= pts.mean(axis=0)
            pts += initial_wrist.cpu().numpy()+[.02, 0, .04]
        soft.initial = pts.astype(np.float32)
        soft.reset()  # One initial placement. No subsequent particle/node control.
    disabled = []
    if a.negative:
        for prim in env.sim.stage.Traverse():
            if "/robot/" in str(prim.GetPath()) and prim.HasAPI(UsdPhysics.CollisionAPI):
                UsdPhysics.CollisionAPI(prim).CreateCollisionEnabledAttr(False)
                disabled.append(str(prim.GetPath()))
    eye = [[1.1, -1.15, 1.5]] if a.close_camera else [[1.5, -1.8, 1.5]]
    look = [[.43, -.32, .92]] if a.close_camera else [[.2, -.15, .9]]
    if a.mode == "garment_play":
        eye, look = [[1.15, -1.18, 1.65]], [[.47, -.25, .86]]
    camera.set_world_poses_from_view(torch.tensor(eye, device=a.device),
                                     torch.tensor(look, device=a.device))
    initial_state = soft.read()
    np.savez_compressed(a.out/"initial_state.npz", positions=initial_state["positions"],
                        velocities=initial_state["velocities"],
                        robot_joint_positions=robot.data.joint_pos.cpu().numpy(),
                        robot_joint_velocities=robot.data.joint_vel.cpu().numpy())
    soft.export_asset(a.out/"asset.usda")
    env.sim.stage.GetRootLayer().Export(str(a.out/"initial.usda"))
    q0 = robot.data.joint_pos.clone()
    command_q = q0.clone()
    arm_ids = [i for i, n in enumerate(robot.joint_names)
               if n.startswith("right_") and any(t in n for t in ("shoulder", "elbow", "wrist"))]
    finger_ids = [i for i, n in enumerate(robot.joint_names) if n.startswith("right_dex1")]
    arrays, velocities, commands, joint_states, wrists, frames, water, pads = [], [], [], [], [], [], [], []
    cup_poses = []
    wrist_quaternions, tip_targets = [], []
    start = time.monotonic()
    scene_setup_seconds = start-launch_start-app_launch_seconds
    env_step_including_render_seconds = state_readback_seconds = 0.
    for i in range(a.frames):
        t = i/30
        target = initial_wrist.clone()
        target_quat = initial_wrist_quat.clone()
        if t >= 1.5:
            target += torch.tensor([0., 0., min(.18, (t-1.5)*.12)], device=a.device)
        if t >= 3:
            target += torch.tensor([min(.15, (t-3)*.1), 0., 0.], device=a.device)
        if a.mode == "sleeve":
            # Wrist + 152 mm fingertip starts outside the cuff at x=.42 m,
            # advances into the sleeve, then fully withdraws.
            target = torch.tensor([.23, -.24, .96], device=a.device) + torch.tensor(
                [min(.22, max(0., t-1)*.11) if t < 3.5 else max(0., .22-(t-3.5)*.11), 0., 0.],
                device=a.device)
            if a.sleeve_fixture:
                travel = env._autobench_sleeve_fixture["insertion_wrist_delta_x_m"]
                distance = (min(travel, max(0., t-1)*travel/2) if t < 3.5 else
                            max(0., travel-(t-3.5)*travel/2))
                target = initial_wrist+torch.tensor([distance, 0., 0.], device=a.device)
        if a.kind == "fluid":
            from isaaclab.utils.math import quat_apply, quat_mul, quat_from_angle_axis
            tip = torch.tensor([[.152, 0., 0.]], device=a.device)
            initial_tip = initial_wrist+quat_apply(initial_wrist_quat[None], tip)[0]
            grasp_tip = torch.as_tensor(np.asarray(soft.position)+soft.cup_grasp_offset,
                                       device=a.device, dtype=torch.float32)
            # Retreat before lateral alignment, then enter the handle gap
            # along the finger axis. A diagonal approach struck the handle
            # with the outside of one open finger and pushed it away.
            retreat = initial_tip.clone()
            retreat[0] = grasp_tip[0]-.08
            aligned = grasp_tip-torch.tensor([.08, 0., 0.], device=a.device)
            if t < .4:
                grip_target = initial_tip+(retreat-initial_tip)*(t/.4)
            elif t < .9:
                grip_target = retreat+(aligned-retreat)*((t-.4)/.5)
            else:
                grip_target = aligned+(grasp_tip-aligned)*min(1., (t-.9)/.5)
            u = t-.5
            lift = min(.15, max(0., u-1.5)*.15) if u < 5.5 else max(0., .15-(u-5.5)*.15)
            grip_target += torch.tensor([0., 0., lift], device=a.device)
            over_receiver = min(.10, max(0., u-2.)*.14) if u < 5.5 else max(0., .10-(u-5.5)*.10)
            grip_target += torch.tensor([0., -over_receiver, 0.], device=a.device)
            angle = min(1.6, max(0., u-2.7)*1.2) if u < 4.3 else max(0., 1.6-(u-4.3)*1.6)
            if a.slow_pour:
                lift = min(.15, max(0., t-2.)*.15) if t < 12. else max(0., .15-(t-12.)*.1)
                over_receiver = min(.10, max(0., t-2.5)*.14) if t < 12. else max(0., .10-(t-12.)*.1)
                # Replace the fast trajectory's translation, preserving approach.
                grip_target[1] = (aligned+(grasp_tip-aligned)*min(1., (t-.9)/.5))[1] if t >= .9 else grip_target[1]
                if t >= 1.4:
                    grip_target = grasp_tip+torch.tensor([0., -over_receiver, lift], device=a.device)
                angle = min(1.6, max(0., t-3.2)*(1.6/6.)) if t < 10.2 else max(0., 1.6-(t-10.2)*(1.6/1.5))
            rotation = quat_from_angle_axis(torch.tensor([angle], device=a.device),
                                            torch.tensor([[1., 0., 0.]], device=a.device))
            target_quat = quat_mul(rotation, initial_wrist_quat[None])[0]
            target = grip_target-quat_apply(target_quat[None], tip)[0]
        if a.mode == "garment_play":
            from isaaclab.utils.math import quat_apply, quat_mul, quat_from_angle_axis
            # Fingertip contact sweep/lift over the table. No garment attachments
            # or node writes. This is a material manipulation demo, not scoring.
            keys = np.array([[0, .34, -.28, 1.03],
                             [2, .34, -.28, 1.03],
                             [3.2, .43, -.28, .825],
                             [4.6, .61, -.28, .83],
                             [5.8, .63, -.28, .99],
                             [7.3, .49, -.28, .86],
                             [8.5, .46, -.28, .835],
                             [10, .68, -.28, .835],
                             [11, .66, -.28, 1.04],
                             [14, .34, -.28, 1.04]])
            if motion:
                keys = np.asarray(motion["tip_keyframes"], dtype=float)
                if keys.ndim != 2 or keys.shape[1] != 4 or not np.isfinite(keys).all() or not np.all(np.diff(keys[:, 0])>0):
                    raise ValueError("tip_keyframes must be finite, increasing [seconds,x,y,z] rows")
                if "pitch_keyframes_degrees" in motion:
                    pitch = np.asarray(motion["pitch_keyframes_degrees"], dtype=float)
                    angle = np.deg2rad(np.interp(t, pitch[:, 0], pitch[:, 1]))
                    rotation = quat_from_angle_axis(torch.tensor([angle], device=a.device,dtype=torch.float32),
                                                     torch.tensor([[0.,1.,0.]], device=a.device))
                    target_quat = quat_mul(rotation, initial_wrist_quat[None])[0]
            tip_target = torch.tensor([np.interp(t, keys[:, 0], keys[:, k]) for k in (1, 2, 3)],
                                      dtype=torch.float32, device=a.device)
            tip_offset = motion.get("tip_offset_m", [.152,0.,0.]) if motion else [.152,0.,0.]
            target = tip_target-quat_apply(target_quat[None], torch.tensor([tip_offset], device=a.device))[0]
            tip_targets.append(tip_target.cpu().numpy())
        q = command_q.clone()
        dimensions = 6 if a.kind == "fluid" or a.mode in ("edge_pinch", "garment_pinch", "sleeve", "garment_play") else 3
        jac = robot.root_physx_view.get_jacobians()[0, wrist-1, :dimensions, arm_ids]
        # Advanced indexing in torch places arm dimension first in this expression.
        if jac.shape[0] != dimensions:
            jac = jac.T
        error = target-robot.data.body_pos_w[0, wrist]
        if dimensions == 6:
            from isaaclab.utils.math import quat_conjugate, axis_angle_from_quat, quat_mul
            orientation_error = axis_angle_from_quat(quat_mul(
                target_quat[None], quat_conjugate(robot.data.body_quat_w[:, wrist])))[0]
            error = torch.cat([error, orientation_error])
        dq = jac.T @ torch.linalg.solve(jac @ jac.T + .01*torch.eye(dimensions, device=a.device), error)
        # Recompute from measured joints; accumulating an unsatisfied target
        # winds up the command while the physical arm is still catching up.
        q[:, arm_ids] = robot.data.joint_pos[:, arm_ids] + dq.clamp(-.08, .08)
        limits = robot.data.soft_joint_pos_limits
        q = torch.maximum(torch.minimum(q, limits[:, :, 1]), limits[:, :, 0])
        close_start = 0. if a.mode in ("edge_pinch", "garment_pinch") else .5
        q[:, finger_ids] = -.02 if close_start <= t < 4.5 and a.mode != "sleeve" and not a.open_hand else .0245
        if a.kind == "fluid":
            q[:, finger_ids] = -.02 if 1.5 <= t < (14. if a.slow_pour else 7.2) and not a.open_hand else .0245
        if a.mode == "garment_play":
            begin, end = motion.get("close_interval_s", [3.5, 7.5]) if motion else [3.5, 7.5]
            q[:, finger_ids] = -.02 if begin <= t < end else .0245
        command_q = q.clone()
        before_step = time.monotonic()
        env.step(q)
        env_step_including_render_seconds += time.monotonic()-before_step
        before_read = time.monotonic()
        state = soft.read()
        state_readback_seconds += time.monotonic()-before_read
        if a.kind == "fluid":
            water.append({key: state[key] for key in ("source_mass", "target_mass", "outside_mass", "missing_mass")})
            from pxr import Usd
            cup_poses.append(np.asarray(UsdGeom.XformCache(Usd.TimeCode.Default()).GetLocalToWorldTransform(
                env.sim.stage.GetPrimAtPath(soft.cup_path))).copy())
        arrays.append(state["positions"])
        velocities.append(state["velocities"])
        commands.append(q[0].cpu().numpy())
        joint_states.append(robot.data.joint_pos[0].cpu().numpy().copy())
        wrists.append(robot.data.body_pos_w[0, wrist].cpu().numpy().copy())
        wrist_quaternions.append(robot.data.body_quat_w[0, wrist].cpu().numpy().copy())
        from isaaclab.utils.math import quat_apply
        pad_centers = []
        for number, sign in [(1, -1), (2, 1)]:
            body = robot.body_names.index(f"right_dex1_finger_link_{number}")
            offset = torch.tensor([[.1105, sign*.02175, 0.]], device=a.device)
            center = robot.data.body_pos_w[:, body]+quat_apply(robot.data.body_quat_w[:, body], offset)
            pad_centers.append(center[0].cpu().numpy())
        pads.append(pad_centers)
        env.sim.render()
        camera.update(1/30, force_recompute=True)
        frames.append(camera.data.output["rgb"][0, :, :, :3].cpu().numpy().copy())
        if i == ((240 if a.slow_pour else 135) if a.kind == "fluid" else 160):
            # Extra close-up of the same live state, without advancing physics.
            camera.set_world_poses_from_view(torch.tensor([[.9, -1., 1.35]], device=a.device),
                                             torch.tensor([[.4, -.3, .85]], device=a.device))
            for _ in range(3):
                env.sim.render()
            camera.update(1/30, force_recompute=True)
            Image.fromarray(camera.data.output["rgb"][0, :, :, :3].cpu().numpy()).save(a.out/"interaction.png")
            camera.set_world_poses_from_view(torch.tensor(eye, device=a.device),
                                             torch.tensor(look, device=a.device))
        if i in (59, 119, 179, 239, 299, 359, 419, 479):
            Image.fromarray(frames[-1]).save(a.out/f"frame_{i:04d}.png")
        if i % 30 == 0:
            (a.out/"progress.json").write_text(json.dumps({
                "frame": i, "simulation_seconds": (i+1)/30,
                "wall_seconds": time.monotonic()-start}))
    np.savez_compressed(a.out/"trajectory.npz", positions=arrays, velocities=velocities,
                        actions=commands, joint_positions=joint_states, wrist_positions=wrists,
                        finger_pad_centers=pads, cup_world_matrices=cup_poses)
    np.savez_compressed(a.out/"control_tracking.npz", wrist_quaternions=wrist_quaternions,
                        wrist_positions=wrists, tip_targets=tip_targets)
    imageio.mimsave(a.out/"simulation.mp4", frames, fps=30)
    Image.fromarray(frames[0]).save(a.out/"first.png")
    Image.fromarray(frames[-1]).save(a.out/"last.png")
    camera.set_world_poses_from_view(torch.tensor([[.9, -1., 1.35]], device=a.device),
                                     torch.tensor([[.4, -.3, .85]], device=a.device))
    for _ in range(3):
        env.sim.render()
    camera.update(1/30, force_recompute=True)
    Image.fromarray(camera.data.output["rgb"][0, :, :, :3].cpu().numpy()).save(a.out/"detail.png")
    xyz = np.asarray(arrays)
    report = dict(kind=a.kind, frames=a.frames, physics_steps=a.frames*(physics_hz//30), physics_hz=physics_hz,
        simulation_seconds=a.frames/30, fps=30, playback_speed=1.,
        wall_seconds=time.monotonic()-start, robot_fixed_base=robot.is_fixed_base,
        app_launch_seconds=app_launch_seconds, scene_setup_seconds=scene_setup_seconds,
        env_step_including_render_seconds=env_step_including_render_seconds,
        state_readback_seconds=state_readback_seconds,
        control="RoboLab JointPositionAction + damped wrist IK (6D for cup, pinch and sleeve)",
        node_writes="initial placement only", attachments=soft.attachments() if a.kind == "surface" else [],
        mode=a.mode,
        camera={"eye":eye,"look_at":look,"resolution":[960,720] if a.close_camera else [640,480]},
        slow_pour=a.slow_pour,
        motion=motion,
        grip_region=a.grip_region if a.mode == "garment_pinch" else None,
        sleeve_fixture=env._autobench_sleeve_fixture,
        negative_control=a.negative, disabled_colliders=disabled,
        open_hand_control=a.open_hand,
        fixture_conditions=("full G1, fixed base, 8.5 mm initial open pad gap, hanging cloth edge, lowered table"
                            if a.mode == "edge_pinch" else
                            "full G1, fixed base, open pad gap, rigidly placed shirt boundary, lowered table"
                            if a.mode == "garment_pinch" else
                            "full G1 fixed base, one sleeve boundary held by an explicit native support attachment"
                            if a.mode == "sleeve" else "full G1 fixed-base local diagnostic"),
        physics_route="native_surface" if a.kind == "surface" and soft.__class__.__name__ == "SurfaceAdapter"
                      else ("particle_cloth_reference" if a.kind == "surface" else "native_gpu_pbd_fluid"),
        finite=bool(np.isfinite(xyz).all()),
        max_node_displacement_m=float(np.linalg.norm(xyz-xyz[0], axis=2).max()),
        wrist_displacement_m=float(np.linalg.norm(np.asarray(wrists)-wrists[0], axis=1).max()),
        mean_height_samples=xyz[:, :, 2].mean(axis=1).tolist(),
        joint_names=robot.joint_names,
        acceptance="Trajectory recorded; grasp, fold and sleeve success require analysis, not inferred from motion")
    if a.kind == "fluid":
        report["receiver"] = soft.receiver_recipe
        report["water_balance_samples"] = water
        report["cup_initial_fixture"] = {
            "position_m": soft.position, "yaw_degrees": 180.,
            "grasp_offset_m": soft.cup_grasp_offset.tolist(),
            "cup_to_hand_attachment": False, "runtime_cup_pose_writes": False}
    if a.kind == "surface" and soft.shell:
        report["surface_solver"] = soft.solver
        report["surface_material"] = soft.material
        rendered = soft.visual_positions()
        count = len(xyz[-1])
        np.savez_compressed(a.out/"native_skin_state.npz", skin=rendered,
                            physics_before_render=xyz[-1], physics_after_render=soft.read()["positions"],
                            bind_skin=soft.shell_initial, bind_physics=soft.initial)
        report["native_skin_midpoint_error_m"] = float(np.linalg.norm(
            (rendered[:count].astype(float)+rendered[count:])/2-xyz[-1], axis=1).max())
        report["native_skin_bounds_m"] = [rendered.min(0).tolist(), rendered.max(0).tolist()]
        report["native_skin_readback_scope"] = "Native skinned control mesh before graphics subdivision"
        report["render_shell_local_clearance"] = soft.shell_thickness
    (a.out/"result.json").write_text(json.dumps(report, indent=2))
    env.close()
except Exception:
    exit_code = 1
    if "arrays" in locals() and arrays:
        np.savez_compressed(a.out/"partial_trajectory.npz", positions=arrays, velocities=velocities,
                            actions=commands, joint_positions=joint_states, wrist_positions=wrists)
    (a.out/"failure.txt").write_text(traceback.format_exc())
    traceback.print_exc()
finally:
    from isaaclab.sim import SimulationContext
    s = SimulationContext.instance()
    if s is not None:
        s._disable_app_control_on_stop_handle = True
        s.clear_all_callbacks()
    if exit_code:
        app._app.post_quit(exit_code)
    app.close()
raise SystemExit(exit_code)
