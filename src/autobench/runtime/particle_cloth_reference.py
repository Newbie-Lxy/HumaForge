"""Single-garment compatibility diagnostic, NEVER the default cloth builder.

Uses the installed official auto-cloth helper, not project-authored edge springs.
Its spring units are unrelated to the surface FEM material coefficients.
"""
import numpy as np
from .surface import SurfaceAdapter


class ParticleClothReference(SurfaceAdapter):
    def __init__(self, simulation, **kwargs):
        super().__init__(simulation, **kwargs)
        if self.shell:
            raise ValueError("Compatibility reference requires its original single-mesh package, not native surface skinning")
        from pxr import UsdPhysics, Sdf
        from omni.physx.scripts import deformableUtils, particleUtils, physicsUtils
        deformableUtils.remove_deformable_body(self.stage, Sdf.Path(self.path))
        self.system = particleUtils.add_physx_particle_system(
            self.stage, self.path+"CompatibilitySystem",
            simulation_owner=simulation.get_physics_context().prim_path,
            contact_offset=.006, rest_offset=.002, particle_contact_offset=.008,
            solid_rest_offset=.005, solver_position_iterations=64,
            non_particle_collision_enabled=True, global_self_collision_enabled=True, enable_ccd=True)
        material_path = self.path+"CompatibilityMaterial"
        self.extra_exports = {self.path+"CompatibilitySystem": "/Asset/ParticleSystem",
                              material_path: "/Asset/ParticleMaterial"}
        particleUtils.add_pbd_particle_material(self.stage, material_path,
                                                friction=.6, damping=.05, adhesion=0.)
        physicsUtils.add_physics_material_to_prim(self.stage, self.system.GetPrim(), material_path)
        particleUtils.add_physx_particle_cloth(
            self.stage, self.path, None, self.system.GetPath(),
            spring_stretch_stiffness=10000., spring_shear_stiffness=10000.,
            spring_bend_stiffness=.1, spring_damping=.1,
            self_collision=True, self_collision_filter=True)
        mass = float(self.areas.sum()*self.material["density"]*self.material["surface_thickness"])
        UsdPhysics.MassAPI.Apply(self.mesh.GetPrim()).CreateMassAttr(mass)

    def initialize(self):
        import omni.physics.tensors as tensors
        self.tensor_sim = tensors.create_simulation_view("torch")
        self.tensor_sim.set_subspace_roots("/")
        self.particle_view = self.tensor_sim.create_particle_cloth_view(self.path)
        if self.particle_view.count != 1:
            raise RuntimeError("Compatibility particle cloth not found")
        class Proxy:
            def __init__(self, view): self.view = view
            def get_simulation_nodal_positions(self): return self.view.get_positions()
            def get_simulation_nodal_velocities(self): return self.view.get_velocities()
        self.view = Proxy(self.particle_view)
        self.read()

    def set_state(self, positions, velocities=None):
        import torch
        xyz = np.asarray(positions, dtype=np.float32)
        vel = np.zeros_like(xyz) if velocities is None else np.asarray(velocities, dtype=np.float32)
        if xyz.shape != self.initial.shape or vel.shape != xyz.shape or not np.isfinite(xyz).all() or not np.isfinite(vel).all():
            raise ValueError("Invalid compatibility cloth nodal state")
        ids = torch.tensor([0], device=self.device, dtype=torch.int32)
        self.particle_view.set_positions(torch.as_tensor(xyz.reshape(1, -1), device=self.device), ids)
        self.particle_view.set_velocities(torch.as_tensor(vel.reshape(1, -1), device=self.device), ids)

    def read(self, sync_visual=True):
        state = super().read(sync_visual)
        state["physics_route"] = "particle_cloth_reference; not Surface FEM"
        state.pop("nodal_kinematic_targets", None)
        return state

    get_state = read
