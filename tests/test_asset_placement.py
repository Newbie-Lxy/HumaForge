import json
import pytest
from pxr import Usd, UsdGeom, Gf
from autobench.asset_library import AssetLibrary

def test_reference_preserves_root_scale_units_and_up_axis(tmp_path):
    source = Usd.Stage.CreateNew(str(tmp_path / "source.usda"))
    UsdGeom.SetStageMetersPerUnit(source, .01)
    UsdGeom.SetStageUpAxis(source, "Y")
    root = UsdGeom.Xform.Define(source, "/Object")
    root.AddScaleOp().Set(Gf.Vec3f(2.0))
    source.SetDefaultPrim(root.GetPrim())
    cube = UsdGeom.Cube.Define(source, "/Object/Shape")
    cube.CreateSizeAttr(10)
    source.GetRootLayer().Save()
    (tmp_path / "index.json").write_text(json.dumps([{"asset_id":"box", "root":"source.usda"}]))
    target = Usd.Stage.CreateNew(str(tmp_path / "scene.usda"))
    UsdGeom.SetStageMetersPerUnit(target, 1.)
    UsdGeom.SetStageUpAxis(target, "Z")
    prim = AssetLibrary(tmp_path).add_to_stage(target, "box", "/World/Box", (1,2,3))
    box = UsdGeom.BBoxCache(0, ["default"]).ComputeWorldBound(prim.GetPrim()).ComputeAlignedRange()
    assert list(box.GetSize()) == pytest.approx([.2,.2,.2])
    assert list(box.GetMidpoint()) == pytest.approx([1,2,3])


def test_scene_materialization_preserves_source_geometry(tmp_path):
    import subprocess,sys
    from pathlib import Path
    source=Usd.Stage.CreateNew(str(tmp_path/'centimeter.usda'))
    UsdGeom.SetStageMetersPerUnit(source,.01)
    UsdGeom.SetStageUpAxis(source,'Y')
    root=UsdGeom.Xform.Define(source,'/Object');root.AddScaleOp().Set(Gf.Vec3f(2))
    source.SetDefaultPrim(root.GetPrim());UsdGeom.Cube.Define(source,'/Object/Cube').CreateSizeAttr(10)
    source.GetRootLayer().Save()
    spec={'entities':[{'id':'object','kind':'usd_static','usd_path':str(tmp_path/'centimeter.usda'),'pose':{'xyz':[1,2,3],'quaternion_wxyz':[1,0,0,0]}}]}
    (tmp_path/'spec.json').write_text(json.dumps(spec))
    script=Path(__file__).resolve().parents[1]/'scripts/materialize_scene.py'
    subprocess.run([sys.executable,str(script),'--spec',str(tmp_path/'spec.json'),'--out',str(tmp_path/'scene.usda')],check=True,capture_output=True)
    stage=Usd.Stage.Open(str(tmp_path/'scene.usda'))
    bound=UsdGeom.BBoxCache(0,['default']).ComputeWorldBound(stage.GetPrimAtPath('/World/object')).ComputeAlignedRange()
    assert list(bound.GetSize())==pytest.approx([.2,.2,.2])
    assert list(bound.GetMidpoint())==pytest.approx([1,2,3])
