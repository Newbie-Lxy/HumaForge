"""Two initial-scene rebuilds and action sequences through the RoboLab facade."""
import argparse
import json
import sys
import traceback
from pathlib import Path
ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT/"src"))
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'third_party/robolab'))
from isaaclab.app import AppLauncher
p = argparse.ArgumentParser()
p.add_argument("--kind", choices=["surface", "fluid"], required=True)
p.add_argument("--asset", type=Path)
p.add_argument("--out", type=Path, required=True)
p.add_argument("--isosurface", action="store_true")
AppLauncher.add_app_launcher_args(p)
a = p.parse_args()
a.enable_cameras = True
a.out.mkdir(parents=True, exist_ok=False)
app = AppLauncher(a).app
import faulthandler
faulthandler.dump_traceback_later(120, repeat=True)
code = 0
try:
    import numpy as np
    import torch
    from robolab.constants import set_output_dir
    from autobench.runtime.native_soft import NativeSoftRuntime
    set_output_dir(str(a.out/"native"))
    runtime = NativeSoftRuntime(a.kind, a.asset, device=a.device, isosurface=a.isosurface)
    a.device = runtime.env.device
    initial = runtime.get_state()
    records, finals = [], []
    for episode in range(2):
        robot = runtime.env.scene["robot"]
        action = robot.data.default_joint_pos.clone()
        if episode:
            for i, name in enumerate(robot.joint_names):
                if name == "right_shoulder_pitch_joint":
                    action[:, i] -= .3
                if "right_dex1" in name:
                    action[:, i] = -.02
        states = []
        for step in range(60):
            runtime.step(action)
            states.append(runtime.get_state()["asset"]["positions"])
        final = runtime.get_state()
        finals.append(final["asset"]["positions"])
        np.savez_compressed(a.out/f"episode_{episode}.npz", positions=states, action=action.cpu().numpy(),
                            joint_positions=final["robot_joint_positions"])
        camera = runtime.env.scene["inspection_camera"]
        camera.set_world_poses_from_view(torch.tensor([[1.5, -1.8, 1.5]], device=a.device),
                                         torch.tensor([[.25, -.25, .85]], device=a.device))
        from PIL import Image
        Image.fromarray(runtime.render()[0, :, :, :3]).save(a.out/f"episode_{episode}.png")
        skin_error = None
        if a.kind == "surface" and runtime.asset.shell:
            skin = runtime.asset.visual_positions().astype(float)
            n = len(final["asset"]["positions"])
            skin_error = float(np.linalg.norm((skin[:n]+skin[n:])/2-final["asset"]["positions"], axis=1).max())
        print(f"RESET {episode}: beginning full reconstruction", flush=True)
        runtime.reset()
        print(f"RESET {episode}: reconstruction finished", flush=True)
        restored = runtime.get_state()
        records.append({"episode": episode,
            "reset_asset_error_m": float(np.max(np.abs(restored["asset"]["positions"]-initial["asset"]["positions"]))),
            "reset_asset_velocity_error_m_s": float(np.max(np.abs(restored["asset"]["velocities"]-initial["asset"]["velocities"]))),
            "reset_robot_error_rad_m": float(np.max(np.abs(restored["robot_joint_positions"]-initial["robot_joint_positions"]))),
            "reset_robot_velocity_error": float(np.max(np.abs(restored["robot_joint_velocities"]-initial["robot_joint_velocities"]))),
            "reset_cup_matrix_error": (float(np.max(np.abs(restored["asset"]["cup_world_matrix"]-
                                                           initial["asset"]["cup_world_matrix"])))
                                       if a.kind == "fluid" else 0.),
            "native_skin_midpoint_error_m": skin_error,
            "reset_seconds": runtime.last_reset_seconds})
    report = {"reset_method": "Full initial scene/solver/robot/sensor reconstruction",
              "arbitrary_snapshot_restore": False, "episodes": records,
              "action_sequence_asset_difference_m": float(np.max(np.abs(finals[0]-finals[1]))),
              "reset_pass": all(r["reset_asset_error_m"] < .001 and r["reset_robot_error_rad_m"] < .001 and
                                r["reset_asset_velocity_error_m_s"] < .001 and r["reset_robot_velocity_error"] < .001 and
                                r["reset_cup_matrix_error"] < .001 for r in records),
              "native_skin_pass": all(r["native_skin_midpoint_error_m"] is None or
                                      r["native_skin_midpoint_error_m"] < .002 for r in records),
              "steps_per_episode": 480}
    (a.out/"result.json").write_text(json.dumps(report, indent=2))
    code = 0 if report["reset_pass"] and report["native_skin_pass"] else 2
    runtime.close()
except Exception:
    code = 1
    if "records" in locals():
        (a.out/"partial_validation.json").write_text(json.dumps(records, indent=2))
    (a.out/"failure.txt").write_text(traceback.format_exc())
    traceback.print_exc()
finally:
    faulthandler.cancel_dump_traceback_later()
    from isaaclab.sim import SimulationContext
    s = SimulationContext.instance()
    if s is not None:
        s._disable_app_control_on_stop_handle = True
        s.clear_all_callbacks()
    if code:
        app._app.post_quit(code)
    app.close()
raise SystemExit(code)
