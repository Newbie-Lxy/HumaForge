"""Photo-supported candle/E14 and reflector/E27 kits using measured-state mating.

Only the screw algorithm is reused from the validated pear-bulb kit. Different
interface dimensions, inertia, geometry and gains require their own PhysX run.
"""
from dataclasses import asdict
import math
import numpy as np
from .humanoid_lamp import E27Interface, ScrewSpec, build_lamp

STYLE_CONFIGS = {
    "candle": {
        "interface_type": "E14", "dimensions_m": [.035, .035, .100],
        "mass_kg": .025, "center_of_mass_m": [0, 0, .047],
        "diagonal_inertia_kg_m2": [.000021, .000021, .0000038],
        "pitch_m": .0028, "capture_radius_m": .001,
        "socket_outer_radius_m": .0165, "socket_inner_radius_m": .008,
        "socket_wall_height_m": .035, "fixture_yaw_gain": .0015,
        "fixture_tilt_gain": .022, "fixture_angular_damping": .001,
        "style_description": "Slender clear candle shell with pointed crown and visible filament.",
    },
    "reflector": {
        "interface_type": "E27", "dimensions_m": [.063, .063, .102],
        "mass_kg": .055, "center_of_mass_m": [0, 0, .062],
        "diagonal_inertia_kg_m2": [.000052, .000052, .000024],
        "pitch_m": .0036, "capture_radius_m": .0015,
        "socket_outer_radius_m": .029, "socket_inner_radius_m": .015,
        "socket_wall_height_m": .03, "fixture_yaw_gain": .004,
        "fixture_tilt_gain": .030, "fixture_angular_damping": .002,
        "style_description": "Broad R63 reflector bowl and output face above a narrow clear glass neck.",
    },
}


class LampStyleInterface(E27Interface):
    def __init__(self, style, mouth_z=.72):
        self.style = style
        cfg = STYLE_CONFIGS[style]
        spec = ScrewSpec(mouth_z=mouth_z, pitch_m=cfg["pitch_m"],
                         capture_radius_m=cfg["capture_radius_m"])
        if style == "candle":
            spec.angular_damping = .0007
            spec.tilt_stiffness = .022
            spec.detent_torque_nm = .003
        super().__init__(spec)

    def wrench(self, position, quaternion, velocity, omega):
        force, torque = super().wrench(position, quaternion, velocity, omega)
        if self.style == "candle" and self.engaged:
            # The shared E27 end stop assumes a larger inertia. Replace only
            # its two explicit torque terms for E14, without writing state or
            # changing capture/release logic. Defaults in the verified E27
            # controller and existing pear package remain intact.
            error = self.angle - self.spec.turns * 2 * math.pi
            if error > -.08:
                torque[2] -= float(np.clip(-.12 * error, -self.spec.detent_torque_nm, self.spec.detent_torque_nm))
                torque[2] += float(np.clip(-.025 * error, -self.spec.detent_torque_nm, self.spec.detent_torque_nm))
            if error > 0:
                torque[2] += .90 * error + .0024 * max(0., omega[2])
            self.last["constraint_torque_Nm"] = torque.tolist()
        return force, torque

    def metadata(self):
        result = super().metadata()
        result.update(interface_type=STYLE_CONFIGS[self.style]["interface_type"],
                      semantic_subtype=self.style,
                      validation_status="REQUIRES_THIS_STYLE_PHYSX_EVIDENCE",
                      parameters=asdict(self.spec),
                      end_stop_parameters=({"stiffness_nm_rad": .10, "damping_nm_s_rad": .0006,
                                            "detent_stiffness_nm_rad": .025} if self.style == "candle" else
                                           {"stiffness_nm_rad": 1., "damping_nm_s_rad": .003,
                                            "detent_stiffness_nm_rad": .12}),
                      dimensions_source="Photo-supported engineering estimates; nominal E14/E27 and R63 names are not manufacturing tolerance certification.",
                      limitations=["Equivalent compliant thread; not resolved tooth contact.",
                                   "Finite retention; glass fracture/electricity/heat excluded.",
                                   "Robot execution untested.",
                                   "Photos show separate real components; the assembled simulation kit is a declared combination design."])
        return result


def build_lamp_style(stage, style, bulb_usd, mouth_z=.72):
    from pxr import Gf, Sdf, UsdGeom, UsdPhysics, UsdShade
    cfg = STYLE_CONFIGS[style]
    info = build_lamp(stage, bulb_usd, mouth_z)
    for name in ("Screw", "Neck", "Envelope"):
        stage.RemovePrim("/World/Bulb/" + name)
    bulb = stage.GetPrimAtPath("/World/Bulb")
    mass = UsdPhysics.MassAPI(bulb)
    mass.CreateMassAttr(cfg["mass_kg"])
    mass.CreateCenterOfMassAttr(Gf.Vec3f(*cfg["center_of_mass_m"]))
    mass.CreateDiagonalInertiaAttr(Gf.Vec3f(*cfg["diagonal_inertia_kg_m2"]))
    for i in range(32):
        path = f"/World/Socket/wall_{i}"
        geom = UsdGeom.Cube(stage.GetPrimAtPath(path))
        radius = (cfg["socket_outer_radius_m"] + cfg["socket_inner_radius_m"]) / 2
        th = i * 2 * math.pi / 32
        ops = {op.GetOpName(): op for op in geom.GetOrderedXformOps()}
        ops["xformOp:translate"].Set(Gf.Vec3d(radius * math.cos(th), radius * math.sin(th),
                                             mouth_z - cfg["socket_wall_height_m"] / 2))
        ops["xformOp:scale"].Set(Gf.Vec3f(
            cfg["socket_outer_radius_m"] - cfg["socket_inner_radius_m"],
            2 * math.pi * radius / 32 * 1.15, cfg["socket_wall_height_m"]))
    if style == "candle":
        base = UsdGeom.Cylinder(stage.GetPrimAtPath("/World/Socket/base"))
        base.GetRadiusAttr().Set(.019)
        base.GetOrderedXformOps()[0].Set(Gf.Vec3d(0, 0, mouth_z - .039))
        for label, x in (("left", -.027), ("right", .027)):
            ear = UsdGeom.Cube(stage.GetPrimAtPath("/World/Socket/ear_" + label))
            ops = {op.GetOpName(): op for op in ear.GetOrderedXformOps()}
            ops["xformOp:translate"].Set(Gf.Vec3d(x, 0, mouth_z - .042))
            ops["xformOp:scale"].Set(Gf.Vec3f(.020, .012, .003))
        mount = UsdGeom.Cube(stage.GetPrimAtPath("/World/Socket/mount"))
        ops = {op.GetOpName(): op for op in mount.GetOrderedXformOps()}
        ops["xformOp:translate"].Set(Gf.Vec3d(0, 0, mouth_z - .050))
        ops["xformOp:scale"].Set(Gf.Vec3f(.08, .05, .013))
    metal = UsdShade.Material(stage.GetPrimAtPath("/World/Materials/Metal"))
    glass = UsdShade.Material(stage.GetPrimAtPath("/World/Materials/Bulb"))
    def collider(name, kind, z, radius, length=None, scale=None):
        g = getattr(UsdGeom, kind).Define(stage, "/World/Bulb/" + name)
        g.AddTranslateOp().Set(Gf.Vec3d(0, 0, z))
        g.CreateRadiusAttr(radius)
        if length is not None:
            g.CreateHeightAttr(length)
        if scale is not None:
            g.AddScaleOp().Set(Gf.Vec3f(*scale))
        UsdPhysics.CollisionAPI.Apply(g.GetPrim())
        UsdShade.MaterialBindingAPI.Apply(g.GetPrim()).Bind(metal if name == "Screw" else glass)
        if bulb_usd:
            g.CreatePurposeAttr("guide")
        return g
    if style == "candle":
        collider("Screw", "Cylinder", .010, .007, .020)
        collider("GlassBody", "Sphere", .055, 1., scale=(.0175, .0175, .035))
        collider("GlassTip", "Sphere", .089, 1., scale=(.0085, .0085, .011))
    else:
        collider("Screw", "Cylinder", .0125, .0135, .025)
        collider("ClearNeck", "Cylinder", .040, .0145, .030)
        for i, (z, r, h) in enumerate(((.058, .018, .008), (.067, .024, .010),
                                       (.080, .029, .016), (.094, .0315, .016))):
            collider("ReflectorBand_" + str(i), "Cylinder", z, r, h)
    info.update(semantic_subtype=style, interface_type=cfg["interface_type"],
                bulb_mass_kg=cfg["mass_kg"], bulb_dimensions_m=cfg["dimensions_m"],
                mass_inertia_source="Per-style positive engineering estimates, not manufacturer measurements.",
                diagonal_inertia_kg_m2=cfg["diagonal_inertia_kg_m2"],
                collision="Analytic per-style bulb envelope; 32 separate ceramic socket wall boxes preserve interface opening.",
                reference_manifest="workspace/humanoid_assets_20261020/references_lamp_20261021/" + style + "_reference_media.json",
                assembly_design="Real separately photographed bulb/socket components plus inferred mounting plate/support fixture.",
                fixture_gains={k: v for k, v in cfg.items() if k.startswith("fixture_")})
    return info
