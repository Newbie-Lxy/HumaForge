"""CPU-only preparation of an accepted single-body Artisan USD.

This changes only mounting semantics. It does not generate geometry or establish
contact/grasp success. Kept separate from the original articulated converter.
"""
from __future__ import annotations
import argparse
import hashlib
import json
from pathlib import Path
import xml.etree.ElementTree as ET


def matching_vertex_sets(a, b, tolerance=1e-7):
    """USD may weld OBJ seam vertices and round double coordinates to float.

    Check both directed distances; count/order equality is not geometric identity.
    Chunked queries bound memory and need only the existing numpy dependency.
    """
    import numpy as np
    a=np.asarray(a);b=np.asarray(b)
    if a.ndim!=2 or b.ndim!=2 or a.shape[1:]!=(3,) or b.shape[1:]!=(3,) or not len(a) or not len(b):return False
    if not np.isfinite(a).all() or not np.isfinite(b).all():return False
    for left,right in ((a,b),(b,a)):
        for start in range(0,len(left),32):
            distances=np.sum((left[start:start+32,None,:]-right[None,:,:])**2,axis=2)
            if np.any(distances.min(axis=1)>tolerance**2):return False
    return True


def prepare(source: Path, output: Path, motion: str):
    import numpy as np
    from pxr import Gf, Sdf, Usd, UsdGeom, UsdPhysics
    source=Path(source).resolve();output=Path(output).resolve()
    if motion not in ('free','fixed'):raise ValueError('Explicit free/fixed motion required')
    xml=ET.parse(source/'object.urdf').getroot();links=xml.findall('link')
    if len(links)!=1 or xml.findall('joint'):raise ValueError('Requires exactly one URDF body and zero joints')
    link=links[0];inertial=link.find('inertial');tensor=inertial.find('inertia').attrib
    mass=float(inertial.find('mass').get('value'))
    inertia=np.array([[float(tensor['i'+a+b if a<=b else 'i'+b+a]) for b in 'xyz'] for a in 'xyz'])
    origin=inertial.find('origin');xyz=[float(x) for x in origin.get('xyz','0 0 0').split()] if origin is not None else [0.,0.,0.]
    rpy=[float(x) for x in origin.get('rpy','0 0 0').split()] if origin is not None else [0.,0.,0.]
    # URDF inertia axes are rotated relative to the link frame (Rz Ry Rx).
    c=np.cos(rpy);s=np.sin(rpy)
    rx=np.array([[1,0,0],[0,c[0],-s[0]],[0,s[0],c[0]]]);ry=np.array([[c[1],0,s[1]],[0,1,0],[-s[1],0,c[1]]]);rz=np.array([[c[2],-s[2],0],[s[2],c[2],0],[0,0,1]])
    rotation=rz@ry@rx;inertia=rotation@inertia@rotation.T
    if not np.isfinite(inertia).all() or not np.isfinite(mass) or mass<=0 or min(np.linalg.eigvalsh(inertia))<=0:raise ValueError('Invalid source inertia/mass')
    stage=Usd.Stage.Open(str(source/'object.usd'))
    if not stage or not stage.GetDefaultPrim():raise ValueError('Native USD has no default prim')
    if UsdGeom.GetStageMetersPerUnit(stage)!=1 or UsdGeom.GetStageUpAxis(stage)!='Z':raise ValueError('Native USD must be metre/Z-up')
    # Native Artisan embeds geometry; reject external assets/layers so a flattened
    # copy cannot accidentally leave dependencies outside its frozen package.
    if len(stage.GetUsedLayers())!=2:raise ValueError('Native single-body USD must be self-contained (root and session layers)')
    for p in stage.Traverse():
        for attr in p.GetAttributes():
            if attr.GetTypeName() in (Sdf.ValueTypeNames.Asset,Sdf.ValueTypeNames.AssetArray) and attr.Get():raise ValueError('External USD dependency is not supported')
    stage=Usd.Stage.Open(stage.Flatten())
    bodies=[p for p in stage.Traverse() if p.HasAPI(UsdPhysics.RigidBodyAPI)]
    if len(bodies)!=1 or any(p.IsA(UsdPhysics.Joint) for p in stage.Traverse()):raise ValueError('Native USD must contain one rigid body and no joints')
    body=bodies[0];m=UsdPhysics.MassAPI(body)
    q=m.GetPrincipalAxesAttr().Get();r=np.array(Gf.Matrix3d(Gf.Quatd(q.GetReal(),Gf.Vec3d(q.GetImaginary())))).T
    actual_inertia=r@np.diag(m.GetDiagonalInertiaAttr().Get())@r.T
    if not np.isclose(m.GetMassAttr().Get(),mass,rtol=2e-3,atol=2e-5):raise ValueError('Native USD mass differs from URDF')
    if not np.allclose(m.GetCenterOfMassAttr().Get(),xyz,rtol=2e-3,atol=2e-5):raise ValueError('Native USD center of mass differs from URDF')
    if not np.allclose(actual_inertia,inertia,rtol=2e-3,atol=2e-5):raise ValueError('Native USD inertia differs from URDF')
    colliders=[p for p in stage.Traverse() if p.HasAPI(UsdPhysics.CollisionAPI)]
    if len(colliders)!=len(link.findall('collision')) or not colliders:raise ValueError('Native USD collision count differs from URDF')
    for p in colliders:
        if p.IsA(UsdGeom.Mesh) and UsdPhysics.MeshCollisionAPI(p).GetApproximationAttr().Get() not in ('convexHull','convexDecomposition'):
            raise ValueError('Free rigid mesh requires an explicit convex collision approximation')
    collision_mapping=[]
    for index,collision in enumerate(link.findall('collision')):
        prim=stage.GetPrimAtPath(body.GetPath().AppendChild(f'col_{index}'))
        if not prim and len(colliders)==1:prim=colliders[0]
        if not prim or not prim.HasAPI(UsdPhysics.CollisionAPI):raise ValueError('Native collision ordering changed')
        row={'usd_path':str(prim.GetPath()),'usd_name':prim.GetName(),'source_name':collision.get('name'),'source_index':index}
        mesh=collision.find('geometry/mesh')
        if mesh is not None:
            path=(source/mesh.get('filename')).resolve();path.relative_to(source)
            vertices=np.array([[float(v) for v in line.split()[1:4]] for line in path.read_text().splitlines() if line.startswith('v ')])
            vertices*=np.array([float(v) for v in mesh.get('scale','1 1 1').split()])
            native=UsdGeom.Mesh(prim);points=np.array(native.GetPointsAttr().Get())
            if not matching_vertex_sets(vertices,points):
                raise ValueError('USD collision points differ from named native URDF mesh')
            row.update(mesh_sha256=hashlib.sha256(path.read_bytes()).hexdigest(),vertices_match=True,
                       source_vertices=len(vertices),usd_vertices=len(points),matching_tolerance_m=1e-7)
            counts=list(native.GetFaceVertexCountsAttr().Get());faces=np.array(native.GetFaceVertexIndicesAttr().Get()).reshape(-1,3) if all(n==3 for n in counts) else None
            convex=False
            if faces is not None:
                triangles=points[faces];normals=np.cross(triangles[:,1]-triangles[:,0],triangles[:,2]-triangles[:,0])
                norms=np.linalg.norm(normals,axis=1);valid=norms>1e-12
                unit=normals[valid]/norms[valid,None];origins=triangles[valid,0]
                convex=bool(valid.any())
                for start in range(0,len(unit),64):
                    normal=unit[start:start+64];origin=origins[start:start+64]
                    distances=normal@points.T-np.einsum('ij,ij->i',origin,normal)[:,None]
                    if not np.all((distances.max(axis=1)<=1e-7)|(distances.min(axis=1)>=-1e-7)):
                        convex=False;break
            if convex:
                # Preserve the upstream CoACD pieces as convex hulls. Its USD
                # exporter otherwise recooks collision_manifest paths because
                # it recognizes only the older /collision/ directory spelling.
                UsdPhysics.MeshCollisionAPI(prim).CreateApproximationAttr('convexHull')
            row['verified_convex']=convex
        collision_mapping.append(row)
    # No object state edits occur at runtime. These are immutable initialization
    # properties: a carried object has gravity and no world/root constraint.
    removed=[]
    for p in stage.Traverse():
        if p.HasAPI(UsdPhysics.ArticulationRootAPI):p.RemoveAPI(UsdPhysics.ArticulationRootAPI);removed.append(str(p.GetPath()))
    rb=UsdPhysics.RigidBodyAPI(body);rb.CreateRigidBodyEnabledAttr(True);rb.CreateKinematicEnabledAttr(motion=='fixed')
    body.CreateAttribute('physxRigidBody:disableGravity',Sdf.ValueTypeNames.Bool).Set(False)
    output.mkdir(parents=True,exist_ok=False)
    stage.GetRootLayer().Export(str(output/'object.usd'))
    report={'pass':True,'method':'CPU native USD single-rigid mounting preparation','runtime_kind':'usd_rigid',
        'motion':motion,'mass_kg':mass,'source_link':link.get('name'),'rigid_body_path':str(body.GetPath()),
        'joints':{},'collision_count':len(colliders),'colliders':[str(p.GetPath()) for p in colliders],
        'collision_mapping':collision_mapping,
        'articulation_roots_removed':removed,'gravity_enabled':True,'kinematic_enabled':motion=='fixed',
        'inertia_matches_urdf':True,'geometry_regenerated':False,'physics_steps':0,'robot_task_acceptance':False,
        'source_hashes':{str(p.relative_to(source)):hashlib.sha256(p.read_bytes()).hexdigest() for p in source.rglob('*') if p.is_file()},
        'limitations':['CPU structural/inertia audit only; actual PhysX loading/contact/grasp acceptance still required.']}
    (output/'conversion.json').write_text(json.dumps(report,indent=2))
    return report


def main():
    p=argparse.ArgumentParser();p.add_argument('--source',required=True);p.add_argument('--out',required=True);p.add_argument('--motion',choices=['free','fixed'],required=True)
    args=p.parse_args();print(json.dumps(prepare(Path(args.source),Path(args.out),args.motion)))


if __name__=='__main__':main()
