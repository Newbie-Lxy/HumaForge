"""Finite GPU PBD water in the caller's existing PhysX scene, 107.3 only."""
import numpy as np
import json
from pathlib import Path


class FluidAdapter:
    def __init__(self, simulation, path="/World/Water", position=(0, 0, .42),
                 samples=(12, 12, 12), spacing=.006, isosurface=False, asset=None, smoothing=False,
                 receiver_position=None, receiver=None):
        from pxr import UsdGeom, UsdPhysics, PhysxSchema, Gf, Vt, Sdf
        from omni.physx.scripts import particleUtils, physicsUtils
        self.sim, self.stage, self.path = simulation, simulation.stage, path
        from .soft_readback import UsdReadback
        self.readback = UsdReadback()
        import omni.kit.app
        self.extension_manager = omni.kit.app.get_app().get_extension_manager()
        self.fabric_was_enabled = self.extension_manager.is_extension_enabled("omni.physx.fabric")
        if isosurface and self.fabric_was_enabled:
            # Match installed ParticlePostProcessingDemo's fabric_compatible=False.
            self.extension_manager.set_extension_enabled_immediate("omni.physx.fabric", False)
        density = 1000.
        self.container_shape = "box"
        if asset is not None:
            config = json.loads((Path(asset)/"physics.json").read_text())
            samples, spacing, density = config["samples"], config["spacing_m"], config["density_kg_m3"]
            self.container_shape = config.get("container_shape", "box")
        self.spacing = spacing
        # 107.3 uses a CUBE of side 2*fluidRestOffset for fluid mass,
        # not a sphere (particles.html, Particle-Set Mass Computation).
        self.mass = density*spacing**3
        if asset is not None:
            # Immutable historical packages retain their authored mass.
            # Rebuild with the current builder to obtain the corrected recipe.
            self.mass = config.get("particle_mass_kg", self.mass)
        # Callers use use_fabric=False for this scene. No global app configuration is edited.
        nx, ny, nz = samples
        self.initial = np.array([((i-(nx-1)/2)*spacing, (j-(ny-1)/2)*spacing,
                                 .025+k*spacing)
                                for k in range(nz) for j in range(ny) for i in range(nx)], np.float32)
        if asset is not None:
            self.initial = np.load(Path(asset)/"initial.npz")["positions"].copy()
        self.initial += position
        particle_contact = spacing/(2*.99*.6)
        # Match the 107.3 documented autocomputation scale. The former 1 mm
        # rest distance allowed the reconstructed liquid to protrude through
        # container surfaces at this 6 mm particle spacing.
        rest_offset, contact_offset = .99*particle_contact, particle_contact
        if asset is not None:
            rest_offset = config.get("rest_offset_m", rest_offset)
            contact_offset = config.get("contact_offset_m", contact_offset)
        self.system = particleUtils.add_physx_particle_system(
            self.stage, path+"System", simulation_owner=simulation.get_physics_context().prim_path,
            particle_contact_offset=particle_contact, fluid_rest_offset=spacing/2,
            solid_rest_offset=.99*particle_contact, contact_offset=contact_offset, rest_offset=rest_offset,
            solver_position_iterations=16, non_particle_collision_enabled=True,
            global_self_collision_enabled=True, max_velocity=3.)
        particleUtils.add_pbd_particle_material(self.stage, path+"Material",
                                                friction=.2, viscosity=.001,
                                                cohesion=0., surface_tension=0., adhesion=0.,
                                                density=density)
        physicsUtils.add_physics_material_to_prim(self.stage, self.system.GetPrim(), path+"Material")
        particleUtils.add_physx_particleset_pointinstancer(
            self.stage, Sdf.Path(path), Vt.Vec3fArray.FromNumpy(self.initial),
            Vt.Vec3fArray.FromNumpy(np.zeros_like(self.initial)), path+"System",
            self_collision=True, fluid=True, particle_group=0,
            particle_mass=self.mass, density=0.)
        self.instancer = UsdGeom.PointInstancer.Get(self.stage, path)
        self.particle_api = PhysxSchema.PhysxParticleSetAPI(self.instancer.GetPrim())
        sphere = UsdGeom.Sphere.Get(self.stage, path+"/particlePrototype0")
        sphere.CreateRadiusAttr(spacing*.45)
        sphere.CreateDisplayColorAttr([(0.03, .28, .65)])
        self.isosurface = isosurface
        self.smoothing = smoothing
        self.position = tuple(position)
        if isosurface:
            import carb
            settings = carb.settings.get_settings()
            render_settings = {"/rtx/translucency/maxRefractionBounces": 12,
                               "/rtx/translucency/enabled": True,
                               "/rtx/reflections/enabled": True}
            self.render_previous = {key: settings.get(key) for key in render_settings}
            for key, value in render_settings.items():
                settings.set(key, value)
            if smoothing:
                PhysxSchema.PhysxParticleSmoothingAPI.Apply(self.system.GetPrim())
            anisotropy = PhysxSchema.PhysxParticleAnisotropyAPI.Apply(self.system.GetPrim())
            anisotropy.CreateScaleAttr(5.)
            anisotropy.CreateMinAttr(1.)
            anisotropy.CreateMaxAttr(2.)
            iso = PhysxSchema.PhysxParticleIsosurfaceAPI.Apply(self.system.GetPrim())
            iso.CreateGridSpacingAttr(spacing/2)
            iso.CreateSurfaceDistanceAttr(spacing*.75)
            iso.CreateMaxVerticesAttr(100000)
            iso.CreateMaxTrianglesAttr(200000)
            import isaaclab.sim as sim
            from pxr import UsdShade
            glass = sim.GlassMdlCfg(glass_color=(1., 1., 1.), glass_ior=1.333,
                                    frosting_roughness=0., thin_walled=False)
            glass.func(path+"Appearance", glass)
            UsdShade.MaterialBindingAPI.Apply(self.system.GetPrim()).Bind(
                UsdShade.Material.Get(self.stage, path+"Appearance"))
        # A single dynamic rigid body with five box colliders, an actual open cavity.
        self.cup_path = path+"Cup"
        cup = UsdGeom.Xform.Define(self.stage, self.cup_path)
        cup.AddTranslateOp().Set(Gf.Vec3d(*position))
        UsdPhysics.RigidBodyAPI.Apply(cup.GetPrim())
        UsdPhysics.MassAPI.Apply(cup.GetPrim()).CreateMassAttr(.15)
        if self.container_shape == "round":
            from .liquid_container import round_cup
            round_cup(self.stage, self.cup_path)
        for name, size, xyz in (
            ("bottom", (.14, .14, .01), (0, 0, 0)),
            ("left", (.01, .14, .14), (-.065, 0, .075)),
            ("right", (.01, .14, .14), (.065, 0, .075)),
            ("front", (.12, .01, .14), (0, -.065, .075)),
            ("back", (.12, .01, .14), (0, .065, .075)),
            ("handle_top", (.05, .012, .012), (.095, 0, .12)),
            ("handle_outer", (.012, .012, .08), (.12, 0, .086)),
            ("handle_bottom", (.05, .012, .012), (.095, 0, .05)),
        ):
            if self.container_shape == "round" and not name.startswith("handle"):
                continue
            cube = UsdGeom.Cube.Define(self.stage, self.cup_path+"/"+name)
            cube.CreateSizeAttr(1.)
            cube.AddTranslateOp().Set(Gf.Vec3d(*xyz))
            cube.AddScaleOp().Set(Gf.Vec3f(*size))
            UsdPhysics.CollisionAPI.Apply(cube.GetPrim())
            coll = PhysxSchema.PhysxCollisionAPI.Apply(cube.GetPrim())
            coll.CreateContactOffsetAttr(.002)
            coll.CreateRestOffsetAttr(0.)
            cube.CreateDisplayColorAttr([(0.65, .68, .72)])
        self.target_origin = np.asarray(position)+[0, -.24, 0] if receiver_position is None else np.asarray(receiver_position)
        self.target_path = path+"Receiver"
        self.receiver_recipe = None
        basin = UsdGeom.Xform.Define(self.stage, self.target_path)
        basin.AddTranslateOp().Set(Gf.Vec3d(*self.target_origin))
        for name, size, xyz in (() if receiver else (
            ("bottom", (.28, .28, .01), (0, 0, 0)),
            ("left", (.01, .28, .08), (-.135, 0, .045)),
            ("right", (.01, .28, .08), (.135, 0, .045)),
            ("front", (.26, .01, .08), (0, -.135, .045)),
            ("back", (.26, .01, .08), (0, .135, .045)),
        )):
            cube = UsdGeom.Cube.Define(self.stage, self.target_path+"/"+name)
            cube.CreateSizeAttr(1.)
            cube.AddTranslateOp().Set(Gf.Vec3d(*xyz))
            cube.AddScaleOp().Set(Gf.Vec3f(*size))
            UsdPhysics.CollisionAPI.Apply(cube.GetPrim())
            coll = PhysxSchema.PhysxCollisionAPI.Apply(cube.GetPrim())
            coll.CreateContactOffsetAttr(.002)
            coll.CreateRestOffsetAttr(0.)
            cube.CreateDisplayColorAttr([(.25, .32, .35)])
        if receiver:
            # The root already exists with its initial translation.
            self.stage.RemovePrim(self.target_path)
            from .fluid_receivers import author
            self.receiver_recipe = author(self.stage, self.target_path, self.target_origin, receiver)
        if isosurface:
            # 107.3 official PhysxParticleSmoothingAPI tests require two app
            # updates before simulation: particle authoring is intentionally deferred.
            import omni.kit.app
            omni.kit.app.get_app().update()
            omni.kit.app.get_app().update()

    def initialize(self):
        if self.isosurface:
            import carb
            carb.settings.get_settings().set_bool("/physics/enableParticleAuthoring", True)
            # The scene is attached only after SimulationContext.reset().
            # Let native authoring process that attachment before recording.
            self.sim.render()
            self.sim.render()
            from pxr import UsdGeom
            # Particle debug spheres remain available in non-isosurface runs.
            # Hide only their rendering here; the finite particle set and
            # PhysxParticleSetAPI remain active for physics and state readback.
            UsdGeom.Imageable(self.instancer.GetPrim()).MakeInvisible()
        self.read()

    def read(self):
        self.readback.sync()
        # With smoothing, display positions differ from physical simulationPoints.
        raw = self.particle_api.GetSimulationPointsAttr().Get() if self.smoothing else None
        self.read_source = "simulationPoints" if raw is not None and len(raw) else "positions"
        if self.smoothing and self.read_source != "simulationPoints":
            import carb
            settings = carb.settings.get_settings()
            diagnostics = {"system_schemas": self.system.GetPrim().GetAppliedSchemas(),
                "enabled_attributes": {a.GetName(): str(a.Get()) for a in self.system.GetPrim().GetAttributes()
                                       if "enabled" in a.GetName().lower()},
                "settings": {k: settings.get(k) for k in ("/physics/suppressReadback", "/physics/updateToUsd",
                             "/physics/updateParticlesToUsd", "/physics/updateVelocitiesToUsd")}}
            raise RuntimeError("Smoothed fluid has no physical simulationPoints readback: "+json.dumps(diagnostics))
        xyz = np.asarray(raw if self.read_source == "simulationPoints" else
                         self.instancer.GetPositionsAttr().Get(), dtype=np.float32).copy()
        vel = np.asarray(self.instancer.GetVelocitiesAttr().Get(), dtype=np.float32).copy()
        if xyz.shape != self.initial.shape or vel.shape != xyz.shape or not np.isfinite(xyz).all() or not np.isfinite(vel).all():
            raise RuntimeError("Invalid live fluid state or particle count changed")
        return dict(positions=xyz, velocities=vel, particle_mass=self.mass,
                    total_mass=len(xyz)*self.mass, source=self.read_source,
                    cup_world_matrix=self.cup_world_matrix(),
                    **self.water_balance(xyz))

    def cup_world_matrix(self):
        from pxr import UsdGeom, Usd
        return np.asarray(UsdGeom.XformCache(Usd.TimeCode.Default()).GetLocalToWorldTransform(
            self.stage.GetPrimAtPath(self.cup_path))).copy()

    def water_balance(self, xyz):
        inverse = np.linalg.inv(self.cup_world_matrix())
        local = np.c_[xyz, np.ones(len(xyz))] @ inverse
        lateral_inside = (np.linalg.norm(local[:, :2], axis=1) <= .06
                          if self.container_shape == "round" else (np.abs(local[:, :2]) <= .06).all(axis=1))
        inside = (lateral_inside &
                  (local[:, 2] >= .005) & (local[:, 2] <= .145))
        target = xyz-self.target_origin
        if self.receiver_recipe:
            from .fluid_receivers import contains
            received = contains(target, self.receiver_recipe) & ~inside
        else:
            received = ((np.abs(target[:, :2]) <= .13).all(axis=1) &
                        (target[:, 2] >= .005) & (target[:, 2] <= .085) & ~inside)
        return {"source_mass": float(inside.sum()*self.mass),
                "target_mass": float(received.sum()*self.mass),
                "outside_mass": float((~inside & ~received).sum()*self.mass),
                "missing_mass": float((len(self.initial)-len(xyz))*self.mass)}

    get_state = read

    def reset(self):
        """Restart the scene's solver from authored initial water, not a snapshot.

        This invalidates all physics views in the containing scene. The scene
        owner must reinitialize robot and surface views after this operation.
        """
        from pxr import Vt, UsdGeom, Gf
        self.sim._disable_app_control_on_stop_handle = True
        self.sim.stop()
        self.instancer.GetPositionsAttr().Set(Vt.Vec3fArray.FromNumpy(self.initial))
        self.instancer.GetVelocitiesAttr().Set(Vt.Vec3fArray.FromNumpy(np.zeros_like(self.initial)))
        cup = UsdGeom.Xformable(self.stage.GetPrimAtPath(self.cup_path))
        for op in cup.GetOrderedXformOps():
            if op.GetOpType() == UsdGeom.XformOp.TypeTranslate:
                op.Set(Gf.Vec3d(*self.position))
        self.sim.reset()
        self.initialize()

    def close(self):
        self.readback.close()
        if self.isosurface:
            import carb
            settings = carb.settings.get_settings()
            for key, value in self.render_previous.items():
                if value is None:
                    settings.destroy_item(key)
                else:
                    settings.set(key, value)
        if self.isosurface and self.fabric_was_enabled:
            self.extension_manager.set_extension_enabled_immediate("omni.physx.fabric", True)

    def export_asset(self, destination):
        from pxr import Usd, UsdGeom, Sdf, PhysxSchema, Vt
        out = Usd.Stage.CreateNew(str(destination))
        root = UsdGeom.Xform.Define(out, "/Asset")
        out.SetDefaultPrim(root.GetPrim())
        UsdGeom.SetStageMetersPerUnit(out, 1.)
        UsdGeom.SetStageUpAxis(out, "Z")
        mapping = {self.path+suffix: "/Asset/Water"+suffix for suffix in
                   ("", "System", "Material", "Appearance", "Cup", "Receiver")
                   if self.stage.GetPrimAtPath(self.path+suffix)}
        flat = self.stage.Flatten()
        for source, target in mapping.items():
            if not Sdf.CopySpec(flat, source, out.GetRootLayer(), target):
                raise RuntimeError("Cannot export native water spec")
        def remap(value):
            value = str(value)
            for source in sorted(mapping, key=len, reverse=True):
                if value == source or value.startswith(source+"/") or value.startswith(source+"."):
                    return Sdf.Path(mapping[source]+value[len(source):])
            return Sdf.Path(value)
        for prim in out.Traverse():
            for rel in prim.GetRelationships():
                rel.SetTargets([remap(t) for t in rel.GetTargets()])
            for attr in prim.GetAttributes():
                if attr.GetConnections():
                    attr.SetConnections([remap(t) for t in attr.GetConnections()])
        PhysxSchema.PhysxParticleSystem.Get(out, "/Asset/WaterSystem").GetSimulationOwnerRel().ClearTargets(True)
        points = UsdGeom.PointInstancer.Get(out, "/Asset/Water")
        points.GetPositionsAttr().Set(Vt.Vec3fArray.FromNumpy(self.initial))
        points.GetVelocitiesAttr().Set(Vt.Vec3fArray.FromNumpy(np.zeros_like(self.initial)))
        out.GetRootLayer().Save()
