"""Offline geometry checks and metric embedding in the isolated garment env."""
import numpy as np


def intersections(v, f):
    import igl
    from scipy.spatial import cKDTree
    tri = v[f]
    lo, hi = tri.min(1), tri.max(1)
    center = tri.mean(1)
    radius = np.linalg.norm(tri-center[:, None], axis=2).max()
    candidates = cKDTree(center).query_pairs(2*radius+1.e-9, output_type="ndarray")
    if not len(candidates):
        return []
    i, j = candidates.T
    keep = np.all(lo[i] <= hi[j]+1.e-9, axis=1) & np.all(lo[j] <= hi[i]+1.e-9, axis=1)
    keep &= ~np.any(f[i, :, None] == f[j, None, :], axis=(1, 2))
    pairs = []
    for i, j in candidates[keep]:
        if igl.tri_tri_intersection_test_3d(*(x.reshape(1, 3) for x in [*tri[i], *tri[j]]))[0]:
            pairs.append([int(i), int(j)])
    return sorted(pairs)


def fit_reference(initial, faces, edges, lengths):
    """Fit sewn metric, regularizing displacement's local Laplacian.

    This produces a static initial/reference mesh. Runtime physics is PhysX.
    """
    from scipy.optimize import least_squares
    from scipy.sparse import coo_matrix, eye, vstack, kron
    n, m = len(initial), len(edges)
    e = np.unique(np.sort(edges, axis=1), axis=0)
    row, col = np.r_[e[:, 0], e[:, 1]], np.r_[e[:, 1], e[:, 0]]
    adj = coo_matrix((np.ones(len(row)), (row, col)), shape=(n, n)).tocsr()
    lap = eye(n)-adj.multiply(1/np.asarray(adj.sum(1)).ravel()[:, None])
    rows = np.repeat(np.arange(m), 6)
    cols = np.column_stack([3*edges[:, 0]+j for j in range(3)]+
                           [3*edges[:, 1]+j for j in range(3)]).ravel()
    edge_pattern = coo_matrix((np.ones(len(rows)), (rows, cols)), shape=(m, 3*n))
    sparsity = vstack([edge_pattern, kron(abs(lap), eye(3)), eye(3*n)]).tocsr()
    def residual(x):
        v = x.reshape(-1, 3)
        return np.r_[np.linalg.norm(v[edges[:, 0]]-v[edges[:, 1]], axis=1)/lengths-1,
                     .03*(lap @ (v-initial)).ravel()/np.median(lengths),
                     .1*(v-initial).ravel()]
    fit = least_squares(residual, initial.ravel(), jac_sparsity=sparsity,
                        max_nfev=200, ftol=1.e-7, xtol=1.e-7)
    rest = fit.x.reshape(-1, 3)
    ratio = np.linalg.norm(rest[edges[:, 0]]-rest[edges[:, 1]], axis=1)/lengths
    pairs = intersections(rest, faces)
    report = dict(fitted_rest_to_pattern_quantiles=np.quantile(ratio, [0, .05, .5, .95, 1]).tolist(),
                  within_5_percent_fraction=float(np.mean(np.abs(ratio-1) <= .05)),
                  fit_evaluations=fit.nfev, fit_success=bool(fit.success),
                  reference_intersections=pairs,
                  fitted_rest_source="offline metric embedding with Laplacian displacement regularization",
                  initial_source="same audited stress-free reference; source initial preserved in source_mesh.npz")
    if pairs or np.max(np.abs(ratio-1)) > .05 or not fit.success:
        raise ValueError("Reference geometry rejected: "+str(report))
    return rest, report


def subdivide(data):
    """Conforming midpoint split; no remeshing, topology changes or sealed holes."""
    f = data["faces"]
    edges, inverse = np.unique(np.sort(np.concatenate(
        [f[:, [0, 1]], f[:, [1, 2]], f[:, [2, 0]]]), axis=1), axis=0, return_inverse=True)
    n, m = len(data["rest"]), len(f)
    ab, bc, ca = (part+n for part in np.split(inverse, 3))
    a, b, c = f.T
    result = {k: np.array(v) for k, v in data.items()}
    result["faces"] = np.concatenate([np.stack(t, axis=1) for t in (
        (a, ab, ca), (ab, b, bc), (ca, bc, c), (ab, bc, ca))])
    for key in ("rest", "initial", "uv"):
        result[key] = np.concatenate([data[key], data[key][edges].mean(1)])
    result["rest_areas"] = np.tile(data["rest_areas"]/4, 4)
    if "face_uv_m" in data:
        a, b, c = np.moveaxis(data["face_uv_m"], 1, 0)
        ab, bc, ca = (a+b)/2, (b+c)/2, (c+a)/2
        result["face_uv_m"] = np.concatenate([np.stack(t, axis=1) for t in (
            (a, ab, ca), (ab, b, bc), (ca, bc, c), (ab, bc, ca))])
    return result, edges
def _point_triangle_distance_squared(query, triangles):
    """Vectorized Euclidean distances, including edges and vertices."""
    a, b, c = triangles[:, 0], triangles[:, 1], triangles[:, 2]
    ab, ac, aq = b-a, c-a, query-a
    aa, bb, cc = (np.einsum("ij,ij->i", x, y) for x, y in ((ab, ab), (ab, ac), (ac, ac)))
    d, e = (np.einsum("ij,ij->i", aq, x) for x in (ab, ac))
    determinant = aa*cc-bb*bb
    u = (cc*d-bb*e)/np.maximum(determinant, 1.e-30)
    v = (aa*e-bb*d)/np.maximum(determinant, 1.e-30)
    projection = a+u[:, None]*ab+v[:, None]*ac
    result = np.where((u >= 0) & (v >= 0) & (u+v <= 1) & (determinant > 1.e-30),
                      np.sum((query-projection)**2, axis=1), np.inf)
    for start, end in ((a, b), (b, c), (c, a)):
        edge = end-start
        t = np.clip(np.sum((query-start)*edge, axis=1) /
                    np.maximum(np.sum(edge*edge, axis=1), 1.e-30), 0, 1)
        result = np.minimum(result, np.sum((query-start-t[:, None]*edge)**2, axis=1))
    return result


def _binding_safe_half_thickness(points, faces, normals, thickness):
    """Keep offset vertices closest to their own incident simulation triangles.

    Closely folded seams can be thinner than the nominal render shell at bind
    time. Locally compress the render thickness, never the physics thickness.
    A centroid bounding sphere includes every triangle that could be closer
    than the incident vertex, so this is not a fixed-k nearest-neighbor guess.
    """
    from scipy.spatial import cKDTree
    triangles = points[faces]
    centers = triangles.mean(axis=1)
    radius = np.linalg.norm(triangles-centers[:, None], axis=2).max()
    candidates = cKDTree(centers).query_ball_point(points, radius+thickness)
    owners = np.repeat(np.arange(len(points)), [len(x) for x in candidates])
    ids = np.concatenate(candidates).astype(np.int64)
    incident = (faces[ids] == owners[:, None]).any(axis=1)
    half = np.full(len(points), thickness/2, dtype=float)
    for _ in range(12):
        bad = np.zeros(len(points), dtype=bool)
        for sign in (-1, 1):
            query = points[owners]+sign*normals[owners]*half[owners, None]
            distance = _point_triangle_distance_squared(query, triangles[ids])
            own, other = np.full(len(points), np.inf), np.full(len(points), np.inf)
            np.minimum.at(own, owners[incident], distance[incident])
            np.minimum.at(other, owners[~incident], distance[~incident])
            bad |= other <= own+1.e-18
        if not bad.any():
            return half
        half[bad] *= .5
    raise ValueError("Coincident garment surfaces prevent unambiguous native skin binding")


def visual_shell(points, faces, thickness, avoid_cross_surface_binding=False):
    """Closed, finite-thickness render shell around an open simulation surface.

    Does not fill the clothing cavity and must never be used as the sim mesh.
    Returns source vertex indices for transferring UV/semantic information.
    """
    import numpy as np
    points, faces = np.asarray(points, dtype=float), np.asarray(faces, dtype=np.int32)
    if not np.isfinite(thickness) or thickness <= 0:
        raise ValueError("Visual thickness must be positive")
    normals = np.zeros_like(points)
    tri = points[faces]
    fn = np.cross(tri[:, 1]-tri[:, 0], tri[:, 2]-tri[:, 0])
    for c in range(3):
        np.add.at(normals, faces[:, c], fn)
    normals /= np.maximum(np.linalg.norm(normals, axis=1, keepdims=True), 1.e-12)
    n = len(points)
    half = (_binding_safe_half_thickness(points, faces, normals, thickness)
            if avoid_cross_surface_binding else np.full(n, thickness/2))
    xyz = np.concatenate([points+normals*half[:, None], points-normals*half[:, None]])
    edges = np.concatenate([faces[:, [0, 1]], faces[:, [1, 2]], faces[:, [2, 0]]])
    _, inverse, counts = np.unique(np.sort(edges, axis=1), axis=0, return_inverse=True, return_counts=True)
    boundary = edges[counts[inverse] == 1]
    rim = np.asarray([[u, u+n, v+n] for u, v in boundary]+
                     [[u, v+n, v] for u, v in boundary], dtype=np.int32).reshape(-1, 3)
    triangles = np.concatenate([faces, faces[:, ::-1]+n, rim])
    return xyz, triangles, np.tile(np.arange(n), 2)

