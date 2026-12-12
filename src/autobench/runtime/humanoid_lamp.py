"""E27 equivalent screw interface, driven by measured rigid-body state.

No pose/velocity writes occur here. The compliant constraint supplies actual
forces/torques to PhysX. This is an explicitly approximate mechanical interface,
not a geometrically resolved thread, electrical simulation or robot policy.
"""
from dataclasses import dataclass, asdict
import math
from pathlib import Path
import numpy as np


@dataclass
class ScrewSpec:
    mouth_z: float = .72
    pitch_m: float = .0036
    turns: float = 2.
    capture_radius_m: float = .0015
    capture_angle_rad: float = .07
    entry_depth_m: float = .002
    capture_tolerance_m: float = .001
    recapture_clearance_m: float = .003
    rearm_outward_speed_m_s: float = .001
    capture_max_outward_speed_m_s: float = .001
    axial_stiffness: float = 1500.
    radial_stiffness: float = 1200.
    linear_damping: float = 6.
    tilt_stiffness: float = .035
    angular_damping: float = .002
    detent_torque_nm: float = .006


def axes(q):
    """Return body's +Z axis and yaw from measured wxyz quaternion."""
    w, x, y, z = q
    return np.array([2*(x*z+w*y), 2*(y*z-w*x), 1-2*(x*x+y*y)]), math.atan2(2*(w*z+x*y), 1-2*(y*y+z*z))


class E27Interface:
    def __init__(self, spec=None):
        self.spec = spec or ScrewSpec()
        self.reset()

    def reset(self):
        self.engaged = False
        self.capture_armed = True
        self.installed = False
        self.angle = 0.
        self.previous_yaw = None
        self.last = {}
        self.events = []
        self.step = 0

    def wrench(self, position, quaternion, velocity, angular_velocity):
        s = self.spec
        p, v, omega = map(np.asarray, (position, velocity, angular_velocity))
        axis, yaw = axes(quaternion)
        radial = float(np.linalg.norm(p[:2]))
        tilt = math.acos(float(np.clip(axis[2], -1., 1.)))
        entry = s.mouth_z-s.entry_depth_m
        # PhysX-validated measured gate (probe_04). Never activates from a command flag.
        if not self.engaged and not self.capture_armed:
            axial_clear = p[2] > entry+s.recapture_clearance_m and v[2] > s.rearm_outward_speed_m_s
            radial_speed = float(np.dot(p[:2],v[:2]))/max(radial,1e-12)
            radial_clear = radial > s.capture_radius_m+s.recapture_clearance_m and radial_speed > s.rearm_outward_speed_m_s
            if axial_clear or radial_clear:
                self.capture_armed = True
                self.events.append({"step":self.step,"event":"capture_rearmed_after_measured_clearance","position":p.tolist(),"velocity":v.tolist()})
        if (not self.engaged and self.capture_armed and v[2] <= s.capture_max_outward_speed_m_s
                and radial < s.capture_radius_m and tilt < s.capture_angle_rad and abs(p[2]-entry) < s.capture_tolerance_m):
            self.engaged = True
            self.angle = 0.
            self.previous_yaw = yaw
            self.events.append({"step": self.step, "event": "thread_engaged", "position": p.tolist()})
        force, torque = np.zeros(3), np.zeros(3)
        if self.engaged:
            delta = (yaw-self.previous_yaw+math.pi) % (2*math.pi)-math.pi
            self.angle += delta
            self.previous_yaw = yaw
            h = s.pitch_m/(2*math.pi)
            target_z = entry-h*self.angle
            axial_error = p[2]-target_z
            force[:2] = -s.radial_stiffness*p[:2]-s.linear_damping*v[:2]
            force[2] = -s.axial_stiffness*axial_error-s.linear_damping*(v[2]+h*omega[2])
            torque[:2] = s.tilt_stiffness*np.cross(axis, [0., 0., 1.])[:2]-s.angular_damping*omega[:2]
            # Equal energy-gradient terms for V=.5*k*(z-z_entry+h*theta)^2.
            torque[2] = h*force[2]-.0001*omega[2]
            limit = s.turns*2*math.pi
            if self.angle > limit-.08:
                torque[2] += float(np.clip(-.12*(self.angle-limit), -s.detent_torque_nm, s.detent_torque_nm))
            # An estimated end shoulder supplies a stiff unilateral stop. It
            # physically resists further tightening; it never clamps pose/state.
            if self.angle > limit:
                torque[2] += -1.*(self.angle-limit)-.003*max(0.,omega[2])
            was_installed = self.installed
            locked_z = entry-h*limit
            self.installed = (limit-.10 <= self.angle <= limit+.10
                              and abs(axial_error) < .0015 and abs(p[2]-locked_z) < .0015
                              and radial < .002 and tilt < .08)
            if self.installed != was_installed:
                self.events.append({"step": self.step, "event": "installed" if self.installed else "unlocked", "angle": self.angle})
            # Fully unthreaded plus an actual upward separation, not a command flag.
            if self.angle < -.10 and p[2] > entry+.0002:
                self.engaged = self.installed = False
                self.capture_armed = False
                force[:], torque[:] = 0., 0.
                self.events.append({"step": self.step, "event": "thread_released", "position": p.tolist(), "angle": self.angle})
        self.last = {"engaged": self.engaged, "installed": self.installed, "capture_armed":self.capture_armed,
                     "rotation_rad": self.angle, "radial_error_m": radial,
                     "axis_angle_rad": tilt, "tip_z_m": float(p[2]),
                     "coupled_tip_z_m": entry-s.pitch_m*self.angle/(2*math.pi),
                     "constraint_force_N": force.tolist(), "constraint_torque_Nm": torque.tolist()}
        self.step += 1
        return force, torque

    def metadata(self):
        return {"interface_type": "E27", "validation_status":"PHYSX_VALIDATED_PROBE_04", "implementation": "state-gated compliant helical force constraint",
                "parameters": asdict(self.spec),
                "dimensions_source": "60x110mm bulb supplier; socket, capture, pitch/turns and force parameters are declared engineering estimates",
                "motion_authority": "PhysX integrated rigid body; runtime only applies force/torque; no pose animation",
                "release_condition": "measured cumulative unscrew rotation below -0.10rad and actual upward tip separation",
                "connection_condition": "measured axis/radius/depth capture followed by two actual positive revolutions",
                "limitations": ["Equivalent thread, not tooth contact.", "Finite compliant retention, not infinite weld.",
                                "24V source bulb electrical behavior not simulated.", "Robot execution untested."]}


def build_lamp(stage, bulb_usd=None, mouth_z=.72):
    """Photo-supported ceramic socket and replaceable single-body bulb proxy."""
    from pxr import Gf, Sdf, UsdGeom, UsdPhysics, UsdShade
    def material(name, rgb, metallic=0.):
        m = UsdShade.Material.Define(stage, "/World/Materials/"+name)
        sh = UsdShade.Shader.Define(stage, m.GetPath().AppendChild("shader"))
        sh.CreateIdAttr("UsdPreviewSurface")
        sh.CreateInput("diffuseColor", Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(*rgb))
        sh.CreateInput("roughness", Sdf.ValueTypeNames.Float).Set(.36)
        sh.CreateInput("metallic", Sdf.ValueTypeNames.Float).Set(metallic)
        m.CreateSurfaceOutput().ConnectToSource(sh.ConnectableAPI(), "surface")
        return m
    ceramic, metal, glass = material("Ceramic", (.83,.81,.74)), material("Metal", (.47,.43,.32), .8), material("Bulb", (.88,.88,.84))
    def geom(kind, path, xyz, size, mat, collision=True):
        obj = getattr(UsdGeom,kind).Define(stage,path)
        obj.AddTranslateOp().Set(Gf.Vec3d(*xyz))
        if kind=="Cube": obj.CreateSizeAttr(1.);obj.AddScaleOp().Set(Gf.Vec3f(*size))
        elif kind=="Cylinder": obj.CreateRadiusAttr(size[0]);obj.CreateHeightAttr(size[1])
        else: obj.CreateRadiusAttr(size[0])
        UsdShade.MaterialBindingAPI.Apply(obj.GetPrim()).Bind(mat)
        if collision: UsdPhysics.CollisionAPI.Apply(obj.GetPrim())
        return obj
    socket = UsdGeom.Xform.Define(stage,"/World/Socket")
    # Segmented inner wall retains a real circular opening and is entirely static.
    for i in range(32):
        th=i*2*math.pi/32
        b=geom("Cube",f"/World/Socket/wall_{i}",(.022*math.cos(th),.022*math.sin(th),mouth_z-.015),(.014,.005,.03),ceramic)
        rotate=b.AddRotateZOp();rotate.Set(math.degrees(th))
        translate,scale,_=b.GetOrderedXformOps()
        b.SetXformOpOrder([translate,rotate,scale])
    geom("Cylinder","/World/Socket/base",(0,0,mouth_z-.034),(.033,.008),ceramic)
    for x in [-.040,.040]:
        geom("Cube","/World/Socket/ear_"+("left" if x<0 else "right"),(x,0,mouth_z-.035),(.022,.014,.003),metal)
    geom("Cube","/World/Socket/mount",(0,0,mouth_z-.044),(.11,.07,.014),metal)
    geom("Cube","/World/Socket/support",(0,0,(mouth_z-.051)/2),(.025,.025,mouth_z-.051),metal)
    bulb=UsdGeom.Xform.Define(stage,"/World/Bulb")
    bulb.AddTranslateOp().Set(Gf.Vec3d(.08,0,mouth_z+.08))
    bulb.AddOrientOp().Set(Gf.Quatf(1.))
    UsdPhysics.RigidBodyAPI.Apply(bulb.GetPrim())
    mass=UsdPhysics.MassAPI.Apply(bulb.GetPrim());mass.CreateMassAttr(.06)
    mass.CreateCenterOfMassAttr(Gf.Vec3f(0,0,.063))
    mass.CreateDiagonalInertiaAttr(Gf.Vec3f(.000060,.000060,.000024))
    # Author the named USD schema without importing Kit-only PhysxSchema, so the
    # exact asset can also be built and inspected by the project's CPU USD tool.
    bulb.GetPrim().AddAppliedSchema("PhysxRigidBodyAPI")
    bulb.GetPrim().CreateAttribute("physxRigidBody:linearDamping",Sdf.ValueTypeNames.Float).Set(.02)
    bulb.GetPrim().CreateAttribute("physxRigidBody:angularDamping",Sdf.ValueTypeNames.Float).Set(.02)
    if bulb_usd:
        visual=stage.DefinePrim("/World/Bulb/ArtisanAppearance","Xform")
        visual.GetReferences().AddReference(str(Path(bulb_usd).resolve()))
        # Preserve all generator visual meshes; use declared interface colliders.
        from pxr import Usd
        for prim in Usd.PrimRange(visual):
            for api in [UsdPhysics.RigidBodyAPI,UsdPhysics.CollisionAPI,UsdPhysics.MassAPI,UsdPhysics.ArticulationRootAPI]:
                if prim.HasAPI(api):prim.RemoveAPI(api)
            if prim.IsA(UsdPhysics.Joint):prim.SetActive(False)
        collision_vis=False
    else:
        collision_vis=True
    for name,kind,xyz,size,mat in [
        ("Screw","Cylinder",(0,0,.0125),(.0135,.025),metal),
        ("Neck","Cylinder",(0,0,.043),(.018,.036),ceramic),
        ("Envelope","Sphere",(0,0,.08),(.03,),glass)]:
        g=geom(kind,"/World/Bulb/"+name,xyz,size,mat)
        if not collision_vis:g.CreatePurposeAttr("guide")
    return {"bulb_path":"/World/Bulb","socket_path":"/World/Socket",
            "appearance_status":"Artisan source reference" if bulb_usd else "PROVISIONAL validation-only proxy",
            "bulb_usd":str(bulb_usd) if bulb_usd else None,"bulb_mass_kg":.06,
            "mass_inertia_source":"engineering estimates; mass 60g matches Artisan blueprint, inertia scaled from original proxy estimate",
            "bulb_dimensions_m":[.06,.06,.11],"local_tip":[0,0,0],"local_axis":[0,0,1],
            "collision":"3 analytic bulb colliders; 32 separate socket wall segments preserve opening",
            "reference_manifest":"workspace/humanoid_assets_20261020/references/lamp_e27/source.json",
            "mount_height_parameter_m":mouth_z,"robot_execution_status":"untested"}
