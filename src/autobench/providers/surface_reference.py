"""Offline paper-metric fitting; isolated from frozen runtime shell geometry."""
import numpy as np
from .surface_geometry import intersections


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
    attempts = []
    for guarded in (False, True):
        # Only recover from fitting-induced crossings of an initially clean
        # shape. This is offline geometry optimization, never runtime dynamics.
        if guarded:
            if intersections(initial, faces):
                break
            from scipy.spatial import cKDTree
            tri = initial[faces]
            centers = tri.mean(1)
            normals = np.cross(tri[:, 1]-tri[:, 0], tri[:, 2]-tri[:, 0])
            normals /= np.linalg.norm(normals, axis=1, keepdims=True)
            candidates = cKDTree(centers).query_pairs(.04, output_type="ndarray")
            if not len(candidates):
                break
            i, j = candidates.T
            keep = ~np.any(faces[i, :, None] == faces[j, None, :], axis=(1, 2))
            keep &= np.sum(normals[i]*normals[j], axis=1) < -.3
            i, j = i[keep], j[keep]
            if not len(i):
                break
            direction = normals[i]-normals[j]
            direction /= np.linalg.norm(direction, axis=1, keepdims=True)
            gap = np.sum((centers[i]-centers[j])*direction, axis=1)
            direction *= np.where(gap >= 0, 1, -1)[:, None]
            target_gap = np.minimum(np.abs(gap), .0015)
            vertices = np.c_[faces[i], faces[j]]
            columns = (vertices[:, :, None]*3+np.arange(3)).reshape(len(i), 18).ravel()
            guard_pattern = coo_matrix((np.ones(len(columns)),
                (np.repeat(np.arange(len(i)), 18), columns)), shape=(len(i), 3*n))
            sparsity = vstack([sparsity, guard_pattern]).tocsr()

        def residual(x):
            v = x.reshape(-1, 3)
            result = np.r_[np.linalg.norm(v[edges[:, 0]]-v[edges[:, 1]], axis=1)/lengths-1,
                           .03*(lap @ (v-initial)).ravel()/np.median(lengths),
                           .1*(v-initial).ravel()]
            if guarded:
                centers = v[faces].mean(1)
                separation = np.sum((centers[i]-centers[j])*direction, axis=1)
                result = np.r_[result, 10*np.maximum(target_gap-separation, 0)/np.median(lengths)]
            return result

        fit = least_squares(residual, initial.ravel(), jac_sparsity=sparsity,
                            max_nfev=400 if guarded else 200, ftol=1.e-7, xtol=1.e-7)
        rest = fit.x.reshape(-1, 3)
        ratio = np.linalg.norm(rest[edges[:, 0]]-rest[edges[:, 1]], axis=1)/lengths
        pairs = intersections(rest, faces)
        report = dict(fitted_rest_to_pattern_quantiles=np.quantile(ratio, [0, .05, .5, .95, 1]).tolist(),
                      within_5_percent_fraction=float(np.mean(np.abs(ratio-1) <= .05)),
                      fit_evaluations=fit.nfev, fit_success=bool(fit.success),
                      reference_intersections=pairs, layer_order_guards=len(i) if guarded else 0,
                      fitted_rest_source="offline metric embedding with Laplacian displacement regularization"
                         + (" and opposing-layer separation inequalities" if guarded else ""),
                      initial_source="same audited reference; source initial preserved in source_mesh.npz")
        attempts.append(dict(report))
        if not pairs and np.max(np.abs(ratio-1)) <= .05 and fit.success:
            report["fit_attempts"] = attempts
            return rest, report
    raise ValueError("Reference geometry rejected: "+str({"attempts": attempts}))

