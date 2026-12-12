#!/usr/bin/env python3
"""Normalize generated native room outputs and export their actual Blender visuals."""
import argparse
import hashlib
import json
import sys
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parents[1]/"src"))
from autobench.jobs import atomic_json
from autobench.providers.scenesmith import normalize, compile_usd

p = argparse.ArgumentParser()
p.add_argument("output", type=Path)
args = p.parse_args()
dest = args.output/"normalized"
dest.mkdir(exist_ok=True)
spec, instance = normalize(args.output/"house_layout.json",scene_id="scenesmith_robot_laboratory_v1")
atomic_json(dest/"SceneSpec.json", spec)
atomic_json(dest/"SceneInstance.json", instance)
bindings = compile_usd(instance, dest/"room.usda")
atomic_json(dest/"BindingMap.json", bindings)

# Reuse the original generated scene, including actual geometry and PBR textures.
import bpy
bpy.ops.wm.open_mainfile(filepath=str(args.output/"floor_plans/final_floor_plan/floor_plan.blend"))
bpy.ops.wm.usd_export(filepath=str(dest/"visuals.usdc"), export_textures=True,
                     relative_paths=True, root_prim_path="/SceneSmithVisuals")
from pxr import Usd, UsdGeom
stage = Usd.Stage.Open(str(dest/"room.usda"))
vis = UsdGeom.Xform.Define(stage, "/World/Visuals")
vis.GetPrim().GetReferences().AddReference("./visuals.usdc", "/SceneSmithVisuals")
for prim in stage.GetPrimAtPath("/World/Architecture").GetChildren():
    UsdGeom.Imageable(prim).CreateVisibilityAttr("invisible")
stage.GetRootLayer().Save()
instance["visual_scope"] = "Original generated Blender scene exported to USD with PBR textures"
instance["visual_usd"] = "visuals.usdc"
instance.pop("content_hash", None)
instance["content_hash"] = hashlib.sha256(json.dumps(instance, sort_keys=True,separators=(',',':')).encode()).hexdigest()
atomic_json(dest/"SceneInstance.json", instance)
atomic_json(dest/"normalization_complete.json", {"scene_instance_sha256":hashlib.sha256((dest/"SceneInstance.json").read_bytes()).hexdigest(),
                                                "room_usd_sha256":hashlib.sha256((dest/"room.usda").read_bytes()).hexdigest()})
print(json.dumps({"room_usd":str(dest/"room.usda"),"rooms":spec["rooms"],
                  "colliders":len(instance["elements"])}))
