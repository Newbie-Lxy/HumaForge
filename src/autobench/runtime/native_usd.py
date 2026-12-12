"""Inspect an existing RoboLab USD in its native metre-stage composition.

No generated geometry, dynamics, scale guess, simulator, or model call. The
original prim hierarchy, meshes, joints and material references are preserved.
"""
from pathlib import Path
import hashlib
import json


def prepare(source, out, *, native_scene):
    from pxr import Usd, UsdGeom, UsdPhysics, UsdUtils, UsdShade, Sdf
    source=Path(source).resolve();out=Path(out).resolve();native_scene=Path(native_scene).resolve()
    if out.exists():raise FileExistsError(out)
    original=Usd.Stage.Open(str(source));reference=Usd.Stage.Open(str(native_scene))
    if not original or not reference:raise ValueError('USD source or native reference scene could not be opened')
    if str(UsdGeom.GetStageUpAxis(original))!='Z' or UsdGeom.GetStageMetersPerUnit(reference)!=1:
        raise ValueError('Only verified native RoboLab Z-up metre-stage composition supported')
    out.mkdir(parents=True)
    stage=Usd.Stage.CreateNew(str(out/'object.usda'));UsdGeom.SetStageMetersPerUnit(stage,1);UsdGeom.SetStageUpAxis(stage,UsdGeom.Tokens.z)
    root=stage.DefinePrim('/Object','Xform');stage.SetDefaultPrim(root);root.GetReferences().AddReference(str(source))
    bounds=UsdGeom.BBoxCache(0,['default','render']).ComputeWorldBound(root).ComputeAlignedBox()
    colliders=[str(p.GetPath()) for p in stage.Traverse() if p.HasAPI(UsdPhysics.CollisionAPI)]
    bodies=[str(p.GetPath()) for p in stage.Traverse() if p.HasAPI(UsdPhysics.RigidBodyAPI)]
    if not colliders or len(bodies)!=1:raise ValueError('Expected collision geometry and exactly one native rigid body')
    stage.GetRootLayer().Save()
    layers,assets,unresolved=UsdUtils.ComputeAllDependencies(str(source))
    material_substitution=None
    if unresolved:
        if any(not str(path).lower().endswith('.mdl') for path in unresolved):
            raise ValueError('Missing native non-shader dependency: '+repr(unresolved))
        # Some upstream fixtures carry malformed remote MDL URLs. Preserve the
        # composed geometry/physics in a derived layer, replacing only shaders.
        flattened=stage.Flatten()
        stage=None
        flattened.Export(str(out/'object.usda'))
        stage=Usd.Stage.Open(str(out/'object.usda'))
        shader_paths=[str(p.GetPath()) for p in stage.Traverse() if p.IsA(UsdShade.Material) or p.IsA(UsdShade.Shader)]
        for path in sorted(shader_paths,key=len,reverse=True):stage.RemovePrim(path)
        material=UsdShade.Material.Define(stage,'/Object/LocalPreviewMaterial')
        shader=UsdShade.Shader.Define(stage,'/Object/LocalPreviewMaterial/Surface')
        shader.CreateIdAttr('UsdPreviewSurface')
        shader.CreateInput('diffuseColor',Sdf.ValueTypeNames.Color3f).Set((.45,.45,.45))
        shader.CreateInput('roughness',Sdf.ValueTypeNames.Float).Set(.65)
        material.CreateSurfaceOutput().ConnectToSource(shader.ConnectableAPI(),'surface')
        for prim in stage.Traverse():
            if prim.IsA(UsdGeom.Gprim):
                for relation in list(prim.GetRelationships()):
                    if relation.GetName().startswith('material:binding'):prim.RemoveProperty(relation.GetName())
                UsdShade.MaterialBindingAPI.Apply(prim).Bind(material)
        stage.GetRootLayer().Save()
        material_substitution={'reason':'Unavailable upstream remote MDL references',
            'replacement':'Neutral gray UsdPreviewSurface; source appearance not reproduced',
            'scope':'Materials only; native composed mesh, collision and rigid-body attributes preserved'}
    dependencies={str(Path(p).resolve()):hashlib.sha256(Path(p).read_bytes()).hexdigest()
                  for p in [str(source),str(native_scene)]+[l.realPath for l in layers]+list(map(str,assets)) if Path(p).is_file()}
    report={'source':str(source),'source_sha256':dependencies[str(source)],'native_composition_reference':str(native_scene),
        'source_authored_meters_per_unit':original.GetPseudoRoot().HasAuthoredMetadata('metersPerUnit'),
        'source_resolved_meters_per_unit':UsdGeom.GetStageMetersPerUnit(original),'composed_meters_per_unit':1,
        'scale_xyz':[1,1,1],'up_axis':'Z','quaternion_order':'wxyz','root':'/Object',
        'bounds_min_m':list(bounds.GetMin()),'bounds_max_m':list(bounds.GetMax()),
        'collider_paths':colliders,'rigid_body_paths':bodies,'dependency_sha256':dependencies,
        'unresolved_dependencies':list(map(str,unresolved)),
        'material_substitution':material_substitution,
        'scope':'USD composition and collision presence only; physical support and task not tested','license':'unknown'}
    (out/'inspection.json').write_text(json.dumps(report,indent=2))
    return report

def prepare_packaged(source, out):
    """Normalize a packaged USD while preserving its physics and materials."""
    from pxr import Usd, UsdGeom, UsdPhysics, UsdUtils, Gf, Sdf
    source=Path(source).resolve();out=Path(out).resolve()
    if out.exists():raise FileExistsError(out)
    original=Usd.Stage.Open(str(source))
    if not original:raise ValueError('Cannot open packaged USD')
    layers,assets,missing=UsdUtils.ComputeAllDependencies(Sdf.AssetPath(str(source)))
    unsupported=[str(x) for x in missing if str(x) not in ('OmniPBR.mdl','gltf/pbr.mdl')]
    if unsupported:raise ValueError('Missing asset dependencies: '+repr(unsupported))
    out.mkdir(parents=True)
    stage=Usd.Stage.CreateNew(str(out/'object.usda'))
    UsdGeom.SetStageMetersPerUnit(stage,1);UsdGeom.SetStageUpAxis(stage,'Z')
    root=UsdGeom.Xform.Define(stage,'/Object');stage.SetDefaultPrim(root.GetPrim())
    if UsdGeom.GetStageUpAxis(original)=='Y':root.AddRotateXOp().Set(90.)
    root.AddScaleOp().Set(Gf.Vec3f(UsdGeom.GetStageMetersPerUnit(original)))
    stage.DefinePrim('/Object/Source','Xform').GetReferences().AddReference(str(source))
    bounds=UsdGeom.BBoxCache(0,['default','render']).ComputeWorldBound(root.GetPrim()).ComputeAlignedRange()
    colliders=[str(p.GetPath())for p in stage.Traverse()if p.HasAPI(UsdPhysics.CollisionAPI)]
    bodies=[str(p.GetPath())for p in stage.Traverse()if p.HasAPI(UsdPhysics.RigidBodyAPI)]
    articulations=[str(p.GetPath())for p in stage.Traverse()if p.HasAPI(UsdPhysics.ArticulationRootAPI)]
    kind='usd_articulation' if articulations else 'usd_rigid' if len(bodies)==1 else 'usd_static'
    stage.GetRootLayer().Save()
    files={source,*[Path(x.realPath)for x in layers],*[Path(x)for x in assets]}
    dependencies={str(x.resolve()):hashlib.sha256(x.read_bytes()).hexdigest()for x in files if x.is_file()}
    report={'source':str(source),'source_sha256':dependencies[str(source)],'runtime_kind':kind,
            'bounds_min_m':list(bounds.GetMin()),'bounds_max_m':list(bounds.GetMax()),
            'collider_paths':colliders,'rigid_body_paths':bodies,'articulation_paths':articulations,
            'dependency_sha256':dependencies,'renderer_modules':list(map(str,missing)),
            'scope':'Normalized asset composition; authored physics retained; no new task execution'}
    (out/'inspection.json').write_text(json.dumps(report,indent=2));return report

if __name__=='__main__':
    import argparse
    p=argparse.ArgumentParser();p.add_argument('--source',required=True);p.add_argument('--out',required=True);p.add_argument('--native-scene');p.add_argument('--packaged',action='store_true');a=p.parse_args()
    print(json.dumps(prepare_packaged(a.source,a.out) if a.packaged else prepare(a.source,a.out,native_scene=a.native_scene)))
