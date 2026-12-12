"""Installed PhysX hierarchy/skinning, with a render-only finite-thickness shell."""
import numpy as np


def create_shell_hierarchy(adapter):
    from pxr import UsdGeom, Vt
    from omni.physx.scripts import deformableUtils
    import omni.physx
    from autobench.providers.surface_geometry import visual_shell
    s, path = adapter.stage, adapter.path
    UsdGeom.Xform.Define(s, path)
    source_path = path+"CookingSource"
    source = UsdGeom.Mesh.Define(s, source_path)
    source.CreatePointsAttr(Vt.Vec3fArray.FromNumpy(adapter.initial))
    source.CreateFaceVertexCountsAttr([3]*len(adapter.faces))
    source.CreateFaceVertexIndicesAttr(adapter.faces.ravel().tolist())
    source.CreatePurposeAttr("guide")
    xyz, faces, _ = visual_shell(adapter.initial, adapter.faces, adapter.material["surface_thickness"],
                                 avoid_cross_surface_binding=True)
    thickness = np.linalg.norm(xyz[:len(adapter.initial)]-xyz[len(adapter.initial):], axis=1)
    adapter.shell_thickness = {
        "nominal_m": adapter.material["surface_thickness"],
        "minimum_m": float(thickness.min()),
        "compressed_vertices": int((thickness < adapter.material["surface_thickness"]*.99).sum()),
        "vertices": len(adapter.initial),
        "reason": "Local bind-pose clearance; physics thickness is unchanged"}
    skin = UsdGeom.Mesh.Define(s, path+"/Skin")
    skin.CreatePointsAttr(Vt.Vec3fArray.FromNumpy(xyz.astype(np.float32)))
    skin.CreateFaceVertexCountsAttr([3]*len(faces))
    skin.CreateFaceVertexIndicesAttr(faces.ravel().tolist())
    # Render subdivision smooths the skin only; it never remeshes the physics
    # midsurface or changes garment openings / simulation node identities.
    skin.CreateSubdivisionSchemeAttr("catmullClark")
    skin.CreateDoubleSidedAttr(False)
    if not deformableUtils.create_auto_surface_deformable_hierarchy(
            s, path, str(adapter.mesh.GetPath()), source_path, False, True):
        raise RuntimeError("Native surface hierarchy creation failed")
    omni.physx.get_physx_cooking_interface().cook_auto_deformable_body(path)
    cooked = np.asarray(adapter.mesh.GetPointsAttr().Get())
    if cooked.shape != adapter.initial.shape or not np.allclose(cooked, adapter.initial, atol=1.e-6):
        raise RuntimeError("Surface cooking changed node identity; semantic/rest mapping requires explicit remapping")
    adapter.extra_exports = {source_path: "/Asset/CookingSource"}
    # GPU tensor + native skinned rendering needs the native Fabric update.
    # This is scoped to this scene, not a global launcher configuration.
    adapter.sim.cfg.use_fabric = True
    import carb
    settings = carb.settings.get_settings()
    adapter.previous_fabric_enabled = settings.get("/physics/fabricEnabled")
    settings.set_bool("/physics/fabricEnabled", True)
    adapter.sim._load_fabric_interface()
    return skin, xyz.astype(np.float32)


def shell_uv(adapter, face_uv):
    """Front/back retain paper UV seams; rim uses its adjacent triangle UVs."""
    faces = adapter.faces
    edges = np.concatenate([faces[:, [0, 1]], faces[:, [1, 2]], faces[:, [2, 0]]])
    edge_uv = np.concatenate([face_uv[:, [0, 1]], face_uv[:, [1, 2]], face_uv[:, [2, 0]]])
    _, inverse, counts = np.unique(np.sort(edges, axis=1), axis=0, return_inverse=True, return_counts=True)
    uv = edge_uv[counts[inverse] == 1]
    rim = np.concatenate([uv[:, [0, 0, 1]], uv[:, [0, 1, 1]]])
    return np.concatenate([face_uv, face_uv[:, ::-1], rim]).reshape(-1, 2)
