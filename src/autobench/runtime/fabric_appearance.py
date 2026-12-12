"""Scanned cloth appearance on the live surface mesh; no physics changes."""
import json
from pathlib import Path
import numpy as np


def apply_scanned_fabric(adapter, directory):
    from pxr import UsdShade, UsdGeom, Sdf, Vt
    directory = Path(directory).resolve()
    metadata = json.loads((directory/"provenance.json").read_text())
    data = np.load(adapter.asset/"mesh.npz") if hasattr(adapter, "asset") else None
    if data is not None and "face_uv_m" in data:
        uv = data["face_uv_m"].reshape(-1, 2)/metadata["tile_size_m"]
        interpolation = UsdGeom.Tokens.faceVarying
    else:
        if np.ptp(adapter.rest[:, 2]) > 1.e-5:
            raise ValueError("Nonplanar garment needs original face-varying panel UVs in metres")
        uv = (adapter.rest[:, :2]-adapter.rest[:, :2].min(0))/metadata["tile_size_m"]
        interpolation = UsdGeom.Tokens.vertex
    if getattr(adapter, "shell", False):
        from .surface_shell import shell_uv
        face_uv = uv.reshape(-1, 3, 2) if interpolation == UsdGeom.Tokens.faceVarying else uv[adapter.faces]
        uv = shell_uv(adapter, face_uv)
        interpolation = UsdGeom.Tokens.faceVarying
    UsdGeom.PrimvarsAPI(adapter.visual).CreatePrimvar(
        "st", Sdf.ValueTypeNames.TexCoord2fArray, interpolation
    ).Set(Vt.Vec2fArray.FromNumpy(uv.astype(np.float32)))
    path = adapter.path+"Appearance"
    shader = UsdShade.Shader.Get(adapter.stage, path+"/Preview")
    reader = UsdShade.Shader.Define(adapter.stage, path+"/ScannedUV")
    reader.CreateIdAttr("UsdPrimvarReader_float2")
    reader.CreateInput("varname", Sdf.ValueTypeNames.Token).Set("st")
    mappings = {"Diffuse": ("diffuseColor", "rgb", "sRGB"),
                "nor_gl": ("normal", "rgb", "raw"),
                "Rough": ("roughness", "r", "raw")}
    for item in metadata["maps"]:
        name, output, colorspace = mappings[item["map"]]
        tex = UsdShade.Shader.Define(adapter.stage, path+"/Scanned_"+name)
        tex.CreateIdAttr("UsdUVTexture")
        tex.CreateInput("file", Sdf.ValueTypeNames.Asset).Set(str(directory/item["file"]))
        tex.CreateInput("sourceColorSpace", Sdf.ValueTypeNames.Token).Set(colorspace)
        tex.CreateInput("wrapS", Sdf.ValueTypeNames.Token).Set("repeat")
        tex.CreateInput("wrapT", Sdf.ValueTypeNames.Token).Set("repeat")
        tex.CreateInput("st", Sdf.ValueTypeNames.Float2).ConnectToSource(reader.ConnectableAPI(), "result")
        if name == "normal":
            tex.CreateInput("scale", Sdf.ValueTypeNames.Float4).Set((2., 2., 2., 1.))
            tex.CreateInput("bias", Sdf.ValueTypeNames.Float4).Set((-1., -1., -1., 0.))
        elif name == "diffuseColor" and adapter.manifest.get("fabric_tint") is not None:
            tex.CreateInput("scale", Sdf.ValueTypeNames.Float4).Set(
                tuple(adapter.manifest["fabric_tint"])+(1.,))
        value_type = {"roughness": Sdf.ValueTypeNames.Float,
                      "diffuseColor": Sdf.ValueTypeNames.Color3f,
                      "normal": Sdf.ValueTypeNames.Normal3f}[name]
        shader.CreateInput(name, value_type).ConnectToSource(tex.ConnectableAPI(), output)
    return metadata
