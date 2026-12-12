"""Read and instantiate the packaged HumaForge asset library."""
import json,os
from pathlib import Path

class AssetLibrary:
    def __init__(self, root=None):
        self.root = Path(root or os.environ.get("HUMAFORGE_ASSET_ROOT") or Path(__file__).resolve().parents[2]/"assets").resolve()
        self.entries = {e["asset_id"]:e for e in json.loads((self.root/"index.json").read_text())}

    def list(self):
        return [dict(e) for e in self.entries.values()]

    def path(self, asset_id):
        p = (self.root/self.entries[asset_id]["root"]).resolve()
        if not p.is_relative_to(self.root) or not p.is_file():
            raise FileNotFoundError(p)
        return p

    def open(self, asset_id):
        from pxr import Usd
        stage = Usd.Stage.Open(str(self.path(asset_id)))
        if not stage:raise RuntimeError("Could not open asset: "+asset_id)
        return stage

    def add_to_stage(self, stage, asset_id, prim_path, position=(0,0,0)):
        """Place an asset in destination-stage units, retaining source transforms."""
        from pxr import UsdGeom, Gf
        source = self.path(asset_id)
        source_stage = self.open(asset_id)
        target = stage.GetRootLayer().realPath
        reference = os.path.relpath(source, Path(target).parent) if target else str(source)
        root = UsdGeom.Xform.Define(stage, prim_path)
        if root.GetOrderedXformOps():
            raise ValueError("Use a new prim path for each placement")
        root.AddTranslateOp(opSuffix="placement").Set(Gf.Vec3d(*position))
        source_up = UsdGeom.GetStageUpAxis(source_stage)
        target_up = UsdGeom.GetStageUpAxis(stage)
        if source_up != target_up:
            root.AddRotateXOp(opSuffix="up_axis").Set(90.0 if source_up == "Y" else -90.0)
        ratio = UsdGeom.GetStageMetersPerUnit(source_stage) / UsdGeom.GetStageMetersPerUnit(stage)
        root.AddScaleOp(opSuffix="units").Set(Gf.Vec3f(ratio))
        # A child reference preserves any source-root translation/rotation/scale.
        payload = UsdGeom.Xform.Define(stage, root.GetPath().AppendChild("Asset"))
        payload.GetPrim().GetReferences().AddReference(reference)
        return root
