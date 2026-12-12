"""Open, compound-collider receivers with matching particle containment tests."""
import numpy as np

RECIPES = {
    "tray": dict(shape="box", half_x=.15, half_y=.13, height=.06,
                 color=[.34, .48, .57]),
    "bowl": dict(shape="round", bottom_radius=.085, top_radius=.145, height=.09,
                 color=[.80, .63, .40]),
    "cylinder": dict(shape="round", bottom_radius=.105, top_radius=.105, height=.115,
                     color=[.63, .72, .65]),
}


def contains(points, recipe):
    p = np.asarray(points)
    height = recipe["height"]
    vertical = (p[:, 2] >= .005) & (p[:, 2] <= height+.005)
    if recipe["shape"] == "box":
        lateral = (abs(p[:, 0]) <= recipe["half_x"]) & (abs(p[:, 1]) <= recipe["half_y"])
    else:
        radius = recipe["bottom_radius"]+(recipe["top_radius"]-recipe["bottom_radius"])*np.clip(
            (p[:, 2]-.005)/height, 0, 1)
        lateral = np.linalg.norm(p[:, :2], axis=1) <= radius
    return vertical & lateral


def author(stage, path, origin, name):
    from pxr import UsdGeom, UsdPhysics, PhysxSchema, Gf, Vt, UsdShade, Sdf
    recipe = RECIPES[name]
    root = UsdGeom.Xform.Define(stage, path)
    root.AddTranslateOp().Set(Gf.Vec3d(*map(float, origin)))

    def collider(geom):
        UsdPhysics.CollisionAPI.Apply(geom.GetPrim())
        api = PhysxSchema.PhysxCollisionAPI.Apply(geom.GetPrim())
        api.CreateContactOffsetAttr(.002)
        api.CreateRestOffsetAttr(0.)

    def cube(name, position, scale, rotations=(), hidden=False):
        obj = UsdGeom.Cube.Define(stage, path+"/"+name)
        obj.CreateSizeAttr(1.)
        obj.AddTranslateOp().Set(Gf.Vec3d(*map(float, position)))
        if rotations:
            obj.AddRotateZOp().Set(float(rotations[0]))
            obj.AddRotateYOp().Set(float(rotations[1]))
        obj.AddScaleOp().Set(Gf.Vec3f(*map(float, scale)))
        obj.CreateDisplayColorAttr([Gf.Vec3f(*recipe["color"])])
        collider(obj)
        if hidden:
            obj.GetPurposeAttr().Set(UsdGeom.Tokens.guide)
        return obj

    h = recipe["height"]
    if recipe["shape"] == "box":
        x, y = recipe["half_x"], recipe["half_y"]
        cube("bottom", (0, 0, 0), (2*x+.02, 2*y+.02, .01))
        for sign in (-1, 1):
            suffix = "negative" if sign < 0 else "positive"
            cube(f"x_{suffix}", (sign*(x+.005), 0, .005+h/2), (.01, 2*y+.02, h))
            cube(f"y_{suffix}", (0, sign*(y+.005), .005+h/2), (2*x, .01, h))
    else:
        rb, rt = recipe["bottom_radius"], recipe["top_radius"]
        slope = (rt-rb)/h
        angle = np.degrees(np.arctan(slope))
        wall_length = np.hypot(h, rt-rb)
        n = 48
        for i in range(n):
            theta = i*2*np.pi/n
            radius = (rb+rt)/2+.005/np.sqrt(1+slope*slope)
            cube(f"wall_{i}", (radius*np.cos(theta), radius*np.sin(theta), .005+h/2),
                 (.01, 2*(rt+.012)*np.tan(np.pi/n), wall_length+.01),
                 (np.degrees(theta), angle), hidden=True)
        bottom = UsdGeom.Cylinder.Define(stage, path+"/bottom_collision")
        bottom.CreateRadiusAttr(rb+.012)
        bottom.CreateHeightAttr(.01)
        bottom.CreateAxisAttr("Z")
        bottom.GetPurposeAttr().Set(UsdGeom.Tokens.guide)
        collider(bottom)
        profile = [(0, -.005), (rb+.01, -.005), (rt+.01, h+.005),
                   (rt+.008, h+.01), (rt+.002, h+.01), (rt, h+.005),
                   (rb, .005), (0, .005)]
        n = 96
        pts = np.array([[r*np.cos(j*2*np.pi/n), r*np.sin(j*2*np.pi/n), z]
                        for r, z in profile for j in range(n)], dtype=np.float32)
        faces = []
        for i in range(len(profile)-1):
            for j in range(n):
                u, v = i*n+j, i*n+(j+1)%n
                if i == 0: faces.append([u, v+n, u+n])
                elif i == len(profile)-2: faces.append([u, v, u+n])
                else: faces.extend([[u, v, v+n], [u, v+n, u+n]])
        faces = np.asarray(faces)
        mesh = UsdGeom.Mesh.Define(stage, path+"/ceramic")
        mesh.CreatePointsAttr(Vt.Vec3fArray.FromNumpy(pts))
        mesh.CreateFaceVertexCountsAttr([3]*len(faces))
        mesh.CreateFaceVertexIndicesAttr(faces.ravel().tolist())
        mesh.CreateSubdivisionSchemeAttr("none")
        mesh.CreateDoubleSidedAttr(True)
        normals = np.zeros_like(pts)
        tri = pts[faces]
        fn = np.cross(tri[:, 1]-tri[:, 0], tri[:, 2]-tri[:, 0])
        for j in range(3): np.add.at(normals, faces[:, j], fn)
        normals /= np.maximum(np.linalg.norm(normals, axis=1, keepdims=True), 1e-12)
        mesh.CreateNormalsAttr(Vt.Vec3fArray.FromNumpy(normals))
        mesh.SetNormalsInterpolation("vertex")
        mat = UsdShade.Material.Define(stage, path+"/Material")
        shader = UsdShade.Shader.Define(stage, path+"/Material/Shader")
        shader.CreateIdAttr("UsdPreviewSurface")
        shader.CreateInput("diffuseColor", Sdf.ValueTypeNames.Color3f).Set(tuple(recipe["color"]))
        shader.CreateInput("roughness", Sdf.ValueTypeNames.Float).Set(.27)
        mat.CreateSurfaceOutput().ConnectToSource(shader.ConnectableAPI(), "surface")
        UsdShade.MaterialBindingAPI.Apply(mesh.GetPrim()).Bind(mat)
    return dict(recipe, name=name, collider_type="compound primitive slabs; open cavity",
                position_m=list(map(float, origin)), static=True)
