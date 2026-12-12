"""C04 seat-top load from exact proximal-body collision identities.

No controller, timing, pedal, or success-hold changes. Bind geometry once;
per-physics-sample work uses only existing native contact rows and cached maps.
The 2 mm contact-position tolerance is numerical, not an extra task waypoint.
"""
import math

ALLOWED_BODIES = frozenset({'pelvis'} | {
    side + '_' + joint + '_link'
    for side in ('left', 'right')
    for joint in ('hip_pitch', 'hip_roll', 'hip_yaw')
})
TOP_TOLERANCE_M = .002


def select_seat_top(bounds):
    """Largest horizontal plate footprint, from the fixed seat's colliders.

    Excludes tall back/leg colliders geometrically. Rejects ambiguous bindings
    instead of selecting an arbitrary collider or hard-coding world coordinates.
    """
    candidates = []
    for path, (lo, hi) in bounds.items():
        size = [float(hi[i]) - float(lo[i]) for i in range(3)]
        if min(size) <= 0 or not all(math.isfinite(v) for v in (*lo, *hi)):
            continue
        if size[2] < min(size[:2]):
            candidates.append((size[0] * size[1], path, lo, hi))
    if not candidates:
        raise ValueError('C04 seat has no horizontal plate collision geometry')
    candidates.sort(key=lambda item: item[0], reverse=True)
    if len(candidates) > 1 and math.isclose(candidates[0][0], candidates[1][0], rel_tol=1e-6):
        raise ValueError('C04 seat top collider is ambiguous')
    _, path, lo, hi = candidates[0]
    return {path: (tuple(map(float, lo)), tuple(map(float, hi)))}


def _seat_prim_path(seat):
    # Fixed AssetBaseCfg scene extras are XformPrimView, not AssetBase instances.
    # IsaacLab's public prim_paths property resolves concrete paths from _prims.
    paths = getattr(seat, 'prim_paths', None)
    if paths is not None:
        if len(paths) != 1:
            raise ValueError('C04 requires exactly one concrete seat prim')
        return str(paths[0])
    cfg = getattr(seat, 'cfg', None)
    if cfg is None or not getattr(cfg, 'prim_path', None):
        raise ValueError('C04 seat exposes neither prim_paths nor asset cfg')
    return cfg.prim_path.replace('env_.*', 'env_0')


def _static_seat_bounds(world):
    """One initialization-only USD traversal of the fixed seat subtree."""
    from pxr import Usd, UsdGeom, UsdPhysics
    path = _seat_prim_path(world.env.scene['seat'])
    prim = world.env.sim.stage.GetPrimAtPath(path)
    if not prim.IsValid():
        raise ValueError('C04 fixed seat prim is missing')
    cache = UsdGeom.BBoxCache(Usd.TimeCode.Default(), [
        UsdGeom.Tokens.default_, UsdGeom.Tokens.render,
        UsdGeom.Tokens.proxy, UsdGeom.Tokens.guide,
    ])
    bounds = {}
    for child in Usd.PrimRange(prim):
        if not child.HasAPI(UsdPhysics.CollisionAPI):
            continue
        if child.GetAttribute('physics:collisionEnabled').Get() is False:
            continue
        box = cache.ComputeWorldBound(child).ComputeAlignedRange()
        bounds[str(child.GetPath())] = (tuple(box.GetMin()), tuple(box.GetMax()))
    return bounds


class SeatTopSupport:
    def __init__(self, collider_bodies, seat_top_bounds, tolerance=TOP_TOLERANCE_M):
        self.allowed_colliders = frozenset(
            path for path, body in collider_bodies.items() if body in ALLOWED_BODIES
        )
        self.seat_top_bounds = dict(seat_top_bounds)
        self.tolerance = float(tolerance)
        if not self.allowed_colliders or not self.seat_top_bounds:
            raise ValueError('C04 seat support has incomplete collision bindings')

    @classmethod
    def from_world(cls, world):
        if hasattr(world, '_c04_seat_top_support'):
            return world._c04_seat_top_support
        cloud = world.clouds['robot']
        # CollisionCloud already resolves each collider's nearest RigidBodyAPI
        # ancestor and caches eight corners/body ids per collider. Never infer
        # body identity from the /pelvis/ ancestor string in the contact path.
        if len(cloud.ids) != 8 * len(cloud.paths):
            raise ValueError('Unexpected robot CollisionCloud corner layout')
        bodies = {}
        for i, path in enumerate(cloud.paths):
            ids = cloud.ids[8*i:8*i+8]
            if any(int(j) != int(ids[0]) for j in ids):
                raise ValueError('Robot collider has inconsistent body ownership')
            bodies[path] = cloud.ob.body_names[int(ids[0])]
        result = cls(bodies, select_seat_top(_static_seat_bounds(world)))
        world._c04_seat_top_support = result
        return result

    def force(self, rows, dt):
        if dt <= 0:
            raise ValueError('Positive physical timestep required')
        total = 0.
        tolerance = self.tolerance
        for row in rows:
            a, b = row['collider0'], row['collider1']
            if a in self.allowed_colliders:
                bounds = self.seat_top_bounds.get(b)
            elif b in self.allowed_colliders:
                bounds = self.seat_top_bounds.get(a)
            else:
                continue
            if bounds is None:
                continue
            lo, hi = bounds
            x, y, z = row['position']
            if (lo[0]-tolerance <= x <= hi[0]+tolerance
                    and lo[1]-tolerance <= y <= hi[1]+tolerance
                    and abs(z-hi[2]) <= tolerance):
                # Retain the established absolute-vertical-impulse convention.
                total += abs(float(row['impulse'][2]))
        return total / dt
