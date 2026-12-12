"""Normalize real SceneSmith HouseLayout outputs, preserving source identities."""
from __future__ import annotations

import hashlib
import json
from pathlib import Path
import xml.etree.ElementTree as ET


def describe_capabilities():
    return {"provider": "scenesmith", "produce": ["native_floor_plan_workflow"],
            "normalize": ["HouseLayout_to_SceneSpec", "SDF_static_boxes"],
            "compile": ["USD_static_architecture"],
            "unsupported": ["articulated_SDF_import", "furniture_generation_acceptance"],
            "internal_driver": "codex_jobs", "requires_paid_api": False}


def normalize(layout_file, *, scene_id, revision=1):
    path = Path(layout_file).resolve()
    raw = json.loads(path.read_text())
    if not raw.get("room_geometries") or not raw.get("placed_rooms"):
        raise ValueError("SceneSmith has not generated architecture geometry")
    rooms, elements = [], []
    for placed in raw["placed_rooms"]:
        rid = placed["room_id"]
        center = [placed["position"][0]+placed["width"]/2,
                  placed["position"][1]+placed["depth"]/2, 0.0]
        geom = raw["room_geometries"][rid]
        sdf = Path(geom["sdf_path"])
        if not sdf.is_absolute():
            sdf = path.parent/sdf
        root = ET.parse(sdf).getroot()
        if root.findall(".//joint"):
            raise ValueError("Articulated SDF architecture requires a separate importer")
        for link in root.findall(".//link"):
            # Native floor-plan source has zero model/link pose; fail on a new
            # convention rather than silently losing a transform.
            if link.findtext("pose", "0 0 0 0 0 0").split() != ["0"]*6:
                if any(float(v) for v in link.findtext("pose").split()):
                    raise ValueError("Nonzero link pose requires explicit normalization")
            for collision in link.findall("collision"):
                size = collision.findtext("geometry/box/size")
                if size is None:
                    raise ValueError("Unsupported SceneSmith collision shape")
                pose = list(map(float, collision.findtext("pose", "0 0 0 0 0 0").split()))
                if any(pose[3:]):
                    raise ValueError("Rotated source collision needs explicit quaternion conversion")
                semantic_id = f"room:{rid}:collision:{collision.attrib['name']}"
                elements.append({"semantic_id": semantic_id, "kind": "static_box",
                    "size_xyz": list(map(float, size.split())),
                    "pose": {"parent_frame": "world", "xyz": [center[i]+pose[i] for i in range(3)],
                             "quaternion_wxyz": [1,0,0,0]},
                    "source": {"sdf": str(sdf), "link": link.attrib["name"],
                               "collision": collision.attrib["name"]}})
        rooms.append({"semantic_id": "room:"+rid, "size_xy": [placed["width"], placed["depth"]],
                      "center_world": center, "source_sdf": str(sdf),
                      "source_sdf_sha256": hashlib.sha256(sdf.read_bytes()).hexdigest()})
    common = {"schema_version": "1", "id": scene_id, "revision": revision, "version": revision,
              "producer": "scenesmith", "source_sha256": hashlib.sha256(path.read_bytes()).hexdigest(),
              "units": {"length": "m", "mass": "kg", "time": "s", "angle": "rad"},
              "frame": {"handedness": "right", "up": "Z", "quaternion_order": "wxyz"}}
    spec = dict(common, type="SceneSpec", request=raw["house_prompt"], rooms=rooms,
                doors=raw["doors"], windows=raw["windows"], constraints={
                    "placement_valid": raw["placement_valid"], "connectivity_valid": raw["connectivity_valid"]})
    instance = dict(common, type="SceneInstance", elements=elements,
                    checks={"isaac_physics": "not_run"},
                    visual_scope="collision geometry proxy; source textured GLTF retained separately")
    for artifact in (spec, instance):
        artifact["inputs"] = [{"type":"SceneSmithHouseLayout", "sha256":common["source_sha256"]}]
        artifact["content_hash"] = hashlib.sha256(json.dumps(artifact, sort_keys=True, separators=(',',':')).encode()).hexdigest()
    return spec, instance


def compile_usd(instance, destination):
    """Compile exact native SDF collision boxes into static USD architecture.

    The collision proxy deliberately preserves native source approximations
    (window collisions are solid in upstream); it does not claim textured
    visual equivalence to SceneSmith's GLTF room.
    """
    from pxr import Gf, Usd, UsdGeom, UsdPhysics, UsdLux
    stage = Usd.Stage.CreateNew(str(destination))
    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
    UsdGeom.SetStageMetersPerUnit(stage, 1.0)
    world = UsdGeom.Xform.Define(stage, "/World")
    stage.SetDefaultPrim(world.GetPrim())
    bindings = {}
    for i, obj in enumerate(instance["elements"]):
        prim_path = f"/World/Architecture/part_{i}"
        cube = UsdGeom.Cube.Define(stage, prim_path)
        cube.CreateSizeAttr(1.0)
        cube.AddTranslateOp().Set(Gf.Vec3d(*obj["pose"]["xyz"]))
        cube.AddScaleOp().Set(Gf.Vec3f(*obj["size_xyz"]))
        cube.CreateDisplayColorAttr([Gf.Vec3f(.68,.65,.58) if "floor" in obj["semantic_id"] else Gf.Vec3f(.8,.8,.78)])
        UsdPhysics.CollisionAPI.Apply(cube.GetPrim())
        cube.GetPrim().SetCustomDataByKey("semantic_id", obj["semantic_id"])
        bindings[obj["semantic_id"]] = prim_path
    light = UsdLux.DomeLight.Define(stage, "/World/Light")
    light.CreateIntensityAttr(600)
    stage.GetRootLayer().Save()
    return {"type": "BindingMap", "semantic_to_usd": bindings,
            "usd": str(destination), "source_scene_id": instance["id"]}
