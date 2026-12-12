"""Open round cup: native compound box collisions plus a smooth visual shell."""
import numpy as np


def round_cup(stage, path):
    from pxr import UsdGeom, UsdPhysics, PhysxSchema, Gf, Vt, UsdShade, Sdf
    # 32 convex wall slabs. Their inner tangent radius is exactly 60 mm.
    for i in range(32):
        angle = 2*np.pi*i/32
        cube = UsdGeom.Cube.Define(stage, path+f"/collision_wall_{i}")
        cube.CreateSizeAttr(1.)
        cube.AddTranslateOp().Set(Gf.Vec3d(.065*np.cos(angle), .065*np.sin(angle), .075))
        cube.AddRotateZOp().Set(float(np.degrees(angle)))
        cube.AddScaleOp().Set(Gf.Vec3f(.01, 2*.07*np.tan(np.pi/32), .14))
        UsdPhysics.CollisionAPI.Apply(cube.GetPrim())
        coll = PhysxSchema.PhysxCollisionAPI.Apply(cube.GetPrim())
        coll.CreateContactOffsetAttr(.002)
        coll.CreateRestOffsetAttr(0.)
        cube.GetPurposeAttr().Set(UsdGeom.Tokens.guide)
    bottom = UsdGeom.Cylinder.Define(stage, path+"/collision_bottom")
    bottom.CreateRadiusAttr(.07)
    bottom.CreateHeightAttr(.01)
    bottom.CreateAxisAttr("Z")
    UsdPhysics.CollisionAPI.Apply(bottom.GetPrim())
    coll = PhysxSchema.PhysxCollisionAPI.Apply(bottom.GetPrim())
    coll.CreateContactOffsetAttr(.002)
    coll.CreateRestOffsetAttr(0.)
    bottom.GetPurposeAttr().Set(UsdGeom.Tokens.guide)
    # Revolved continuous ceramic wall, rounded rim, and real open cavity.
    profile = [(0., -.005), (.068, -.005), (.07, -.003), (.07, .142),
               (.069, .145), (.066, .146), (.063, .145), (.06, .142),
               (.06, .008), (.057, .005), (0., .005)]
    n = 96
    points = np.array([[r*np.cos(2*np.pi*j/n), r*np.sin(2*np.pi*j/n), z]
                       for r, z in profile for j in range(n)], np.float32)
    faces = []
    for k in range(len(profile)-1):
        for j in range(n):
            u, v = k*n+j, k*n+(j+1)%n
            if k == 0:
                faces.append([u, v+n, u+n])
            elif k == len(profile)-2:
                faces.append([u, v, u+n])
            else:
                faces.extend([[u, v, v+n], [u, v+n, u+n]])
    mesh = UsdGeom.Mesh.Define(stage, path+"/ceramic")
    mesh.CreatePointsAttr(Vt.Vec3fArray.FromNumpy(points))
    mesh.CreateFaceVertexCountsAttr([3]*len(faces))
    mesh.CreateFaceVertexIndicesAttr(np.asarray(faces).ravel().tolist())
    mesh.CreateSubdivisionSchemeAttr("none")
    mesh.CreateDoubleSidedAttr(True)
    normals = np.zeros_like(points)
    tri = points[np.asarray(faces)]
    fn = np.cross(tri[:, 1]-tri[:, 0], tri[:, 2]-tri[:, 0])
    for corner in range(3):
        np.add.at(normals, np.asarray(faces)[:, corner], fn)
    normals /= np.maximum(np.linalg.norm(normals, axis=1, keepdims=True), 1.e-12)
    mesh.CreateNormalsAttr(Vt.Vec3fArray.FromNumpy(normals))
    mesh.SetNormalsInterpolation("vertex")
    material = UsdShade.Material.Define(stage, path+"/CeramicMaterial")
    shader = UsdShade.Shader.Define(stage, path+"/CeramicMaterial/Shader")
    shader.CreateIdAttr("UsdPreviewSurface")
    shader.CreateInput("diffuseColor", Sdf.ValueTypeNames.Color3f).Set((.7, .79, .83))
    shader.CreateInput("roughness", Sdf.ValueTypeNames.Float).Set(.22)
    material.CreateSurfaceOutput().ConnectToSource(shader.ConnectableAPI(), "surface")
    UsdShade.MaterialBindingAPI.Apply(mesh.GetPrim()).Bind(material)
