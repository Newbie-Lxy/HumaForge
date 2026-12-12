"""Native Omni PhysX 107.3 surface bodies; imports require a running Kit app.

No remeshing, external solver, pins, or legacy distance springs are introduced.
Coordinates are world metres with an identity mesh transform.
"""
from pathlib import Path
import json
import numpy as np


DEFAULT_MATERIAL = dict(surface_thickness=0.001, youngs_modulus=2.e5,
                        # PhysX multiplies this coefficient by thickness^3.
                        # It is NOT the already thickness-scaled flexural rigidity.
                        poissons_ratio=0.3, surface_bend_stiffness=2.e5/(12*(1-.3**2)),
                        dynamic_friction=0.6, density=250.)


def set_supported(prim, name, value):
    attr = prim.GetAttribute(name)
    if not attr:
        raise RuntimeError(f"Installed schema does not support {name}")
    if not attr.Set(value):
        raise RuntimeError(f"Cannot set {name}")


class SurfaceAdapter:
    def __init__(self, simulation, asset=None, path="/World/Cloth",
                 position=(0, 0, 1), rotation=None, points=None, faces=None,
                 material=None, solver=None):
        from pxr import UsdGeom, UsdPhysics, PhysxSchema, Vt, Sdf
        from omni.physx.scripts import deformableUtils, physicsUtils
        self.sim, self.stage, self.path = simulation, simulation.stage, path
        self.device = simulation.device
        self.view = None
        self.manifest = {}
        data = None
        if asset is not None:
            self.asset = Path(asset)
            self.manifest = json.loads((self.asset / "manifest.json").read_text())
            data = np.load(self.asset / "mesh.npz")
            points, faces = data["initial"], data["faces"]
        self.shell = bool(self.manifest.get("native_render_shell", False))
        self.material = dict(DEFAULT_MATERIAL, **(material or self.manifest.get("surface_material", {})))
        self.faces = np.asarray(faces, dtype=np.int32)
        R = np.eye(3) if rotation is None else np.asarray(rotation)
        self.initial = (np.asarray(points) @ R.T + position).astype(np.float32)
        self.rest = ((data["rest"] if data is not None else np.asarray(points)) @ R.T + position).astype(np.float32)
        tri = self.rest[self.faces]
        self.areas = np.linalg.norm(np.cross(tri[:, 1]-tri[:, 0], tri[:, 2]-tri[:, 0]), axis=1)/2
        if data is not None:
            self.areas = data["rest_areas"].copy()
        self.mesh = UsdGeom.Mesh.Define(self.stage, path+"/Sim" if self.shell else path)
        self.mesh.CreatePointsAttr(Vt.Vec3fArray.FromNumpy(self.initial))
        self.mesh.CreateFaceVertexCountsAttr([3]*len(self.faces))
        self.mesh.CreateFaceVertexIndicesAttr(self.faces.ravel().tolist())
        self.mesh.CreateDoubleSidedAttr(True)
        self.mesh.CreateSubdivisionSchemeAttr("none")
        self.mesh.CreateDisplayColorAttr([(0.08, 0.34, 0.55)])
        self.solver = dict(iterations=32, rest_offset=.001, contact_offset=.003,
                           collision_pair_updates=4, collision_multiplier=4,
                           **{})
        self.solver.update(self.manifest.get("surface_solver", {}))
        self.solver.update(solver or {})
        if not (self.solver["iterations"] >= 1 and
                0 < self.solver["rest_offset"] < self.solver["contact_offset"]):
            raise ValueError("Invalid native surface solver configuration")
        if data is not None:
            UsdGeom.PrimvarsAPI(self.mesh).CreatePrimvar(
                "st", Sdf.ValueTypeNames.TexCoord2fArray, UsdGeom.Tokens.vertex).Set(data["uv"].tolist())
        if self.shell:
            from .surface_shell import create_shell_hierarchy
            self.visual, self.shell_initial = create_shell_hierarchy(self)
            prim = self.stage.GetPrimAtPath(path)
        else:
            if not deformableUtils.set_physics_surface_deformable_body(self.stage, Sdf.Path(path)):
                raise RuntimeError("Official surface helper failed")
            prim = self.mesh.GetPrim()
            self.visual = self.mesh
        if self.shell and data is not None:
            from .surface_shell import shell_uv
            uv = shell_uv(self, data["uv"][self.faces])
            UsdGeom.PrimvarsAPI(self.visual).CreatePrimvar(
                "st", Sdf.ValueTypeNames.TexCoord2fArray, UsdGeom.Tokens.faceVarying
            ).Set(Vt.Vec2fArray.FromNumpy(uv.astype(np.float32)))
        # Preserve rest geometry independently of posed/folded initialization.
        set_supported(self.mesh.GetPrim(), "omniphysics:restShapePoints", Vt.Vec3fArray.FromNumpy(self.rest))
        if not prim.ApplyAPI("PhysxSurfaceDeformableBodyAPI"):
            raise RuntimeError("PhysxSurfaceDeformableBodyAPI unavailable")
        for name, value in {
            "physxDeformableBody:selfCollision": True,
            # Installed schema minimum is 2*restOffset. Zero is out of range.
            "physxDeformableBody:selfCollisionFilterDistance": 2*self.solver["rest_offset"],
            "physxDeformableBody:enableSpeculativeCCD": True,
            "physxDeformableBody:solverPositionIterationCount": self.solver["iterations"],
            "physxDeformableBody:collisionPairUpdateFrequency": self.solver["collision_pair_updates"],
            "physxDeformableBody:collisionIterationMultiplier": self.solver["collision_multiplier"],
        }.items():
            set_supported(prim, name, value)
        owner = prim.GetRelationship("omniphysics:simulationOwner")
        if not owner:
            raise RuntimeError("Surface schema simulationOwner missing")
        owner.SetTargets([simulation.get_physics_context().prim_path])
        collision = PhysxSchema.PhysxCollisionAPI.Apply(self.mesh.GetPrim())
        collision.CreateRestOffsetAttr(self.solver["rest_offset"])
        collision.CreateContactOffsetAttr(self.solver["contact_offset"])
        self.physics = self.manifest.get("physics", {"engine": "native_surface", "material": self.material})
        if not deformableUtils.add_surface_deformable_material(
                self.stage, path+"Material", **self.material):
            raise RuntimeError("Official surface material helper failed")
        physicsUtils.add_physics_material_to_prim(self.stage, prim, path+"Material")
        from pxr import UsdShade
        appearance = UsdShade.Material.Define(self.stage, path+"Appearance")
        shader = UsdShade.Shader.Define(self.stage, path+"Appearance/Preview")
        shader.CreateIdAttr("UsdPreviewSurface")
        color = self.manifest.get("parameters", {}).get("color", [.08, .34, .55])
        shader.CreateInput("diffuseColor", Sdf.ValueTypeNames.Color3f).Set(tuple(color))
        shader.CreateInput("roughness", Sdf.ValueTypeNames.Float).Set(.85)
        if asset is not None and (self.asset/"weave.png").exists():
            reader = UsdShade.Shader.Define(self.stage, path+"Appearance/UV")
            reader.CreateIdAttr("UsdPrimvarReader_float2")
            reader.CreateInput("varname", Sdf.ValueTypeNames.Token).Set("st")
            texture = UsdShade.Shader.Define(self.stage, path+"Appearance/Texture")
            texture.CreateIdAttr("UsdUVTexture")
            texture.CreateInput("file", Sdf.ValueTypeNames.Asset).Set(str(self.asset/"weave.png"))
            texture.CreateInput("st", Sdf.ValueTypeNames.Float2).ConnectToSource(reader.ConnectableAPI(), "result")
            shader.GetInput("diffuseColor").ConnectToSource(texture.ConnectableAPI(), "rgb")
        appearance.CreateSurfaceOutput().ConnectToSource(shader.ConnectableAPI(), "surface")
        UsdShade.MaterialBindingAPI.Apply(self.visual.GetPrim()).Bind(appearance)
        if self.manifest.get("scanned_fabric"):
            from .fabric_appearance import apply_scanned_fabric
            apply_scanned_fabric(self, self.asset/self.manifest["scanned_fabric"])

    def initialize(self):
        import omni.physics.tensors as tensors
        self.tensor_sim = tensors.create_simulation_view("torch")
        self.tensor_sim.set_subspace_roots("/")
        self.view = self.tensor_sim.create_surface_deformable_body_view(self.path)
        if self.view.count != 1:
            raise RuntimeError("Surface body not found by PhysX tensor API")
        self.read()

    def attachments(self):
        found = []
        for prim in self.stage.Traverse():
            if "Attachment" in prim.GetTypeName() or any(
                    "Attachment" in s and "Auto" not in s for s in prim.GetAppliedSchemas()):
                enabled = [a for a in prim.GetAttributes() if a.GetName().split(":")[-1] == "attachmentEnabled"]
                if any(a.Get() is False for a in enabled):
                    continue
                if any(self.path in str(t) for r in prim.GetRelationships() for t in r.GetTargets()):
                    found.append(str(prim.GetPath()))
        return found

    def read(self, sync_visual=True):
        if self.view is None:
            raise RuntimeError("Surface tensor view is not initialized")
        xyz = self.view.get_simulation_nodal_positions().detach().cpu().numpy().reshape(-1, 3).copy()
        vel = self.view.get_simulation_nodal_velocities().detach().cpu().numpy().reshape(-1, 3).copy()
        if xyz.shape != self.initial.shape or vel.shape != xyz.shape or not np.isfinite(xyz).all() or not np.isfinite(vel).all():
            raise RuntimeError("Invalid surface nodal state")
        if sync_visual and not self.shell:
            from pxr import Vt, UsdGeom
            # Direct GPU tensor mode suppresses USD output in 107.3. This is the
            # identical mesh/topology, not a second skin or a baked animation.
            # The solver state remains authoritative and is never set here.
            self.mesh.GetPointsAttr().Set(Vt.Vec3fArray.FromNumpy(xyz))
            normals = np.zeros_like(xyz)
            triangles = xyz[self.faces]
            face_normals = np.cross(triangles[:, 1]-triangles[:, 0], triangles[:, 2]-triangles[:, 0])
            for corner in range(3):
                np.add.at(normals, self.faces[:, corner], face_normals)
            normals /= np.maximum(np.linalg.norm(normals, axis=1, keepdims=True), 1.e-12)
            self.mesh.CreateNormalsAttr(Vt.Vec3fArray.FromNumpy(normals))
            self.mesh.SetNormalsInterpolation(UsdGeom.Tokens.vertex)
        return dict(positions=xyz, velocities=vel, faces=self.faces,
                    rest_areas=self.areas, attachments=self.attachments(), present=True,
                    visual_deformation="native 107.3 hierarchy/skinning" if self.shell else "same simulation mesh tensor readback",
                    nodal_kinematic_targets="getter failed in installed surface probe; not authored by this adapter")

    get_state = read

    def visual_positions(self):
        """Read the mesh actually consumed by the renderer, not stale USD."""
        if self.shell:
            import omni.usd
            import usdrt
            fabric_stage = usdrt.Usd.Stage.Attach(omni.usd.get_context().get_stage_id())
            mesh = usdrt.UsdGeom.Mesh(fabric_stage.GetPrimAtPath(str(self.visual.GetPath())))
            attr = mesh.GetPointsAttr()
            # Installed usdrt 7.6.1 Get() does not guarantee GPU->CPU sync.
            # This debug-only validation read must not inspect uninitialized
            # host storage. Policy/scoring continue using the PhysX tensors.
            if attr.IsGpuDataValid():
                if not attr.SyncDataToCpu():
                    raise RuntimeError("Could not synchronize native skin to CPU")
            elif not attr.IsCpuDataValid():
                raise RuntimeError("Native skin has neither CPU nor GPU output")
            values = attr.Get()
            # Own the memory: usdrt Vt arrays can release their host staging
            # buffer when the temporary array leaves this function.
            xyz = np.asarray(values, dtype=np.float32).copy()
            if xyz.shape != self.shell_initial.shape or not np.isfinite(xyz).all():
                raise RuntimeError("Native Fabric skin positions unavailable")
            return xyz
        return np.asarray(self.visual.GetPointsAttr().Get(), dtype=np.float32)

    def set_state(self, positions, velocities=None):
        """Nodal initialization only; does not restore internal solver contacts."""
        import torch
        xyz = np.asarray(positions, dtype=np.float32)
        vel = np.zeros_like(xyz) if velocities is None else np.asarray(velocities, dtype=np.float32)
        if xyz.shape != self.initial.shape or vel.shape != xyz.shape or not np.isfinite(xyz).all() or not np.isfinite(vel).all():
            raise ValueError("Invalid surface state")
        ids = torch.tensor([0], dtype=torch.int32, device=self.device)
        self.view.set_simulation_nodal_positions(torch.as_tensor(xyz[None], device=self.device), ids)
        self.view.set_simulation_nodal_velocities(torch.as_tensor(vel[None], device=self.device), ids)

    def reset(self):
        self.set_state(self.initial)

    def close(self):
        self.view = None
        if hasattr(self, "previous_fabric_enabled"):
            import carb
            carb.settings.get_settings().set("/physics/fabricEnabled", self.previous_fabric_enabled)

    def export_asset(self, destination):
        """Export authored initial geometry/materials; the importer supplies its scene."""
        from pxr import Usd, UsdGeom, UsdShade, Sdf, Vt
        import shutil
        destination = Path(destination)
        out = Usd.Stage.CreateNew(str(destination))
        root = UsdGeom.Xform.Define(out, "/Asset")
        out.SetDefaultPrim(root.GetPrim())
        UsdGeom.SetStageMetersPerUnit(out, 1.)
        UsdGeom.SetStageUpAxis(out, "Z")
        flat = self.stage.Flatten()
        mapping = {self.path: "/Asset/Cloth", self.path+"Material": "/Asset/Material",
                   self.path+"Appearance": "/Asset/Appearance"}
        mapping.update(getattr(self, "extra_exports", {}))
        for source, target in mapping.items():
            if not Sdf.CopySpec(flat, source, out.GetRootLayer(), target):
                raise RuntimeError("Cannot copy native surface spec")
        def remap(value):
            value = str(value)
            for source in sorted(mapping, key=len, reverse=True):
                if value == source or value.startswith(source+"/") or value.startswith(source+"."):
                    return Sdf.Path(mapping[source]+value[len(source):])
            return Sdf.Path(value)
        for prim in out.Traverse():
            for rel in prim.GetRelationships():
                rel.SetTargets([remap(t) for t in rel.GetTargets()])
                if rel.GetName() in ("simulationOwner", "omniphysics:simulationOwner"):
                    rel.ClearTargets(True)
            for attr in prim.GetAttributes():
                if attr.GetConnections():
                    attr.SetConnections([remap(t) for t in attr.GetConnections()])
                value = attr.Get()
                if isinstance(value, Sdf.AssetPath) and value.path:
                    source = Path(value.resolvedPath or value.path)
                    if source.is_file():
                        shutil.copy2(source, destination.parent/source.name)
                        attr.Set(Sdf.AssetPath(source.name))
        mesh = UsdGeom.Mesh.Get(out, "/Asset/Cloth/Sim" if self.shell else "/Asset/Cloth")
        mesh.GetPointsAttr().Set(Vt.Vec3fArray.FromNumpy(self.initial))
        if self.shell:
            UsdGeom.Mesh.Get(out, "/Asset/Cloth/Skin").GetPointsAttr().Set(
                Vt.Vec3fArray.FromNumpy(self.shell_initial))
        out.GetRootLayer().Save()
