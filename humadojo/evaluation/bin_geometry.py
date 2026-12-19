"""Original tapered outer shell + actual bottom; exact collision-hull support points."""

import numpy as np
from scipy.spatial import ConvexHull
from scipy.spatial.transform import Rotation


def boundary(cavity):
    paths = list(cavity.paths) + ["authored_top_mouth"]
    keep = [
        i
        for i, p in enumerate(cavity.planes)
        if abs(p[2]) < 0.5
        or "/collision_body_tapered_hollow_shell_cp0/" in paths[i]
        or paths[i] == "authored_top_mouth"
    ]
    if len(keep) < 6:
        raise ValueError("Missing measured cavity boundary")
    return np.asarray(cavity.planes)[keep]


class ExactCollisionPoints:
    def __init__(self, env, name, paths):
        from pxr import UsdGeom, UsdPhysics

        self.ob = env.scene[name]
        xf = UsdGeom.XformCache()
        group = {}
        for path in paths:
            prim = env.sim.stage.GetPrimAtPath(path)
            body = prim
            while body.IsValid() and not body.HasAPI(UsdPhysics.RigidBodyAPI):
                body = body.GetParent()
            idx = self.ob.body_names.index(body.GetName())
            X = xf.GetLocalToWorldTransform(prim) * xf.GetLocalToWorldTransform(body).GetInverse()
            if prim.IsA(UsdGeom.Mesh):
                points = np.asarray(UsdGeom.Mesh(prim).GetPointsAttr().Get(), float)
            elif prim.IsA(UsdGeom.Cube):
                points = (
                    np.array([[x, y, z] for x in [-1, 1] for y in [-1, 1] for z in [-1, 1]])
                    * float(UsdGeom.Cube(prim).GetSizeAttr().Get())
                    / 2
                )
            else:
                raise ValueError("Unbound exact collision primitive " + str(path))
            group.setdefault(idx, []).extend([list(X.Transform(v.tolist())) for v in points])
        self.groups = {}
        for idx, points in group.items():
            p = np.asarray(points)
            self.groups[idx] = p[ConvexHull(p).vertices]
        if not self.groups:
            raise ValueError("No exact original collision points")

    def world(self):
        state = self.ob.data.body_state_w[0].cpu().numpy()
        return np.concatenate(
            [
                Rotation.from_quat(state[i, [4, 5, 6, 3]]).apply(p) + state[i, :3]
                for i, p in self.groups.items()
            ]
        )
