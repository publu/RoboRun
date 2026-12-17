"""Floating-base inverse dynamics with unilateral friction and support-patch bounds.

Contact wrench coordinates are world XYZ forces, then XYZ moments, at each foot
body origin. Patch bounds come from the model's actual box soles at initialization.
"""
import itertools
import weakref

import mujoco
import numpy as np

_WORKSPACES = weakref.WeakKeyDictionary()


def sole_patch(model, data, body):
    boxes = []
    origin = data.xpos[body]
    for g in range(model.ngeom):
        if model.geom_bodyid[g] != body or model.geom_type[g] != mujoco.mjtGeom.mjGEOM_BOX or not model.geom_contype[g]:
            continue
        corners = np.array(list(itertools.product((-1, 1), repeat=3))) * model.geom_size[g]
        boxes.append(corners @ data.geom_xmat[g].reshape(3, 3).T + data.geom_xpos[g] - origin)
    if not boxes:
        raise ValueError('Contact QP requires box sole geometry')
    low = min(b[:, 2].min() for b in boxes)
    vertices = np.vstack([b[b[:, 2] <= low + .002] for b in boxes])
    return np.array([vertices[:, 0].min(), vertices[:, 0].max(), vertices[:, 1].min(), vertices[:, 1].max(), low])


def solve(model, data, dofs, contact_jac, contact_acceleration, task_matrix, task_target, patches, *, previous=None, load_weights=None, known_force=None, torque_limits=None):
    import osqp
    from scipy import sparse
    nv, na, nf = model.nv, len(dofs), contact_jac.shape[0]
    n = nv + na + 2 * nf
    mass = np.zeros((nv, nv)); mujoco.mj_fullM(model, data, mass)
    actuators = np.zeros((nv, na)); actuators[dofs, np.arange(na)] = 1
    P = np.zeros((n, n)); P[:nv, :nv] = task_matrix.T @ task_matrix + np.eye(nv) * .001
    P[nv:nv + na, nv:nv + na] = np.eye(na) * .001
    P[nv + na:nv + na + nf, nv + na:nv + na + nf] = np.eye(nf) * .00001
    P[-nf:, -nf:] = np.eye(nf) * 1e4
    q = np.r_[-task_matrix.T @ task_target, np.zeros(na + 2 * nf)]
    if load_weights is not None:
        for foot, weight in enumerate(load_weights):
            index = nv + na + foot * 6 + 2
            P[index, index] += 5.
            q[index] = -5. * model.body_mass.sum() * 9.81 * weight
    objective_scale = max(1., float(np.max(np.diag(P))))
    P /= objective_scale
    q /= objective_scale
    dynamics = np.hstack([mass, -actuators, -contact_jac.T, np.zeros((nv, nf))])
    constraint = np.hstack([contact_jac, np.zeros((nf, na + nf)), -np.eye(nf)])
    torque = np.zeros((na, n)); torque[:, nv:nv + na] = np.eye(na)
    matrices = [dynamics, constraint, torque]
    bias = data.qfrc_passive - data.qfrc_bias
    if known_force is not None:
        bias = bias + known_force
    limits = np.full(na, 1.72) if torque_limits is None else np.asarray(torque_limits)
    lower = [bias, contact_acceleration, -limits]
    upper = [bias, contact_acceleration, limits]
    for foot, patch in enumerate(patches):
        xmin, xmax, ymin, ymax, z = patch
        # A conservative inset keeps the requested center of pressure inside the sole.
        xmin += .003; xmax -= .003; ymin += .003; ymax -= .003
        rows = []
        for component in (0, 1):
            for sign in (-1, 1):
                row = np.zeros(6); row[component] = sign; row[2] = -.8; rows.append(row)
        # CoP x = -(My-z*Fx)/Fz; CoP y = (Mx+z*Fy)/Fz.
        rows.extend([np.array([z, 0, -xmax, 0, -1, 0]),
                     np.array([-z, 0, xmin, 0, 1, 0]),
                     np.array([0, z, -ymax, 1, 0, 0]),
                     np.array([0, -z, ymin, -1, 0, 0]),
                     np.array([0, 0, -.02, 0, 0, 1]), np.array([0, 0, -.02, 0, 0, -1])])
        cones = np.zeros((len(rows), n)); cones[:, nv + na + foot * 6:nv + na + (foot + 1) * 6] = rows
        normal = np.zeros((1, n)); normal[0, nv + na + foot * 6 + 2] = 1
        matrices.extend([cones, normal]); lower.extend([np.full(len(rows), -np.inf), np.array([0.])])
        upper.extend([np.zeros(len(rows)), np.array([100.])])
    dense = np.vstack(matrices)
    low, high = np.concatenate(lower), np.concatenate(upper)
    key = (nv, na, nf)
    model_workspaces = _WORKSPACES.setdefault(model, {})
    workspace = model_workspaces.get(key)
    if workspace is None:
        pmask = np.eye(n, dtype=bool); pmask[:nv, :nv] = np.triu(np.ones((nv, nv), dtype=bool))
        amask = dense != 0
        amask[:nv, :nv] = True
        amask[:nv, nv + na:nv + na + nf] = True
        amask[nv:nv + nf, :nv] = True
        pp, ap = sparse.csc_matrix(pmask), sparse.csc_matrix(amask)
        pr, pc = pp.indices, np.repeat(np.arange(n), np.diff(pp.indptr))
        ar, ac = ap.indices, np.repeat(np.arange(n), np.diff(ap.indptr))
        pp = pp.astype(float); ap = ap.astype(float)
        pp.data[:], ap.data[:] = P[pr, pc], dense[ar, ac]
        optimizer = osqp.OSQP()
        optimizer.setup(P=pp, q=q, A=ap, l=low, u=high, verbose=False,
                        eps_abs=1e-4, eps_rel=1e-4, max_iter=2000, polishing=False)
        workspace = optimizer, pr, pc, ar, ac
        model_workspaces[key] = workspace
    else:
        optimizer, pr, pc, ar, ac = workspace
        optimizer.update(Px=P[pr, pc], Ax=dense[ar, ac], q=q, l=low, u=high)
    if previous is not None and len(previous) == n:
        optimizer.warm_start(x=previous)
    result = optimizer.solve(raise_error=False)
    valid = result.info.status_val in (1, 2) and result.info.prim_res < .005
    if not valid or not np.isfinite(result.x).all():
        raise RuntimeError(f'Contact QP: {result.info.status}, residual={result.info.prim_res:.4g}')
    return result.x[nv:nv + na], result.x, dict(status=result.info.status, residual=result.info.prim_res,
                                               dual_residual=result.info.dual_res, iterations=result.info.iter,
                                               contact_wrenches=result.x[nv + na:nv + na + nf].reshape(-1, 6).tolist(),
                                               contact_acceleration_slack=float(np.max(np.abs(result.x[-nf:]))))
