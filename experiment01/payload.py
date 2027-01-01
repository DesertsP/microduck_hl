"""Separate, fixed-total-mass follow-up, outside the registered suite.

Use the centered second moment S = integral(rr^T dm) in body coordinates.
I = tr(S) Id - S. Positive S implies positive principal inertias satisfying
the triangle inequalities. All offsets specified in the standing world frame.
"""

import mujoco as mj
import numpy as np

from lab.world import Case

E = np.eye(3)
L = np.arange(2, 7)
R = L + 9
LEGS = np.r_[L, R]
GROUPS = {
    "head": [10],
    "body": [1],
    "legs": LEGS,
    "feet": [6, 15],
    "thigh": [4, 13],
    "shin": [5, 14],
}


def cases():
    out = {"nominal": {}}
    for sign, tag in ((1, "+"), (-1, "-")):
        for k in [10, 20, 40]:
            out[f"headMass{tag}{k}"] = {"head": sign * k}
        for k in [5, 10]:
            out[f"leftMass{tag}{k}"] = {"left": sign * k}
        for k in ("thighFoot", "thighShin", "shinFoot"):
            out[k + tag] = {k: sign * 5}
        for key in GROUPS:
            for ax in ("x", "y"):
                out[key + ax + tag] = {
                    key + ax: sign * (5 if key in ("head", "body") else 3)
                }
        out["bodyz" + tag] = {"bodyz": sign * 5}
        for sign2, tag2 in ((1, "+"), (-1, "-")):
            out["headCombo" + tag + tag2] = {"head": 20 * sign, "headx": 5 * sign2}
            out["legCombo" + tag + tag2] = {"left": 10 * sign, "legsy": 3 * sign2}
        out["batteryMass" + tag] = {"battery": sign * 0.2}
        out["batteryX" + tag] = {"bx": sign * 10}
        out["accessory" + tag] = {"extra": sign}
    out["inertia"] = {"inertia": True}
    out["randomMass"] = {"randomMass": True}
    out["randomCOM"] = {"randomCOM": True}
    out["randomJoint"] = {"randomMass": True, "randomCOM": True}
    out["randomAll"] = {
        "randomMass": True,
        "randomCOM": True,
        "inertia": True,
        "equipment": True,
    }
    return out


def positive(S):
    if np.min(np.linalg.eigvalsh(S)) <= 1e-11:
        raise ValueError("infeasible tensor")


def translate(w, c, S, dm, r0, r1, nominal, radius):
    # Represent a component as a solid sphere with equivalent radius.
    # Remove its original mass & second moment before the changed one is added.
    s0 = E * (radius**2 / 5)
    residual = w - nominal
    if residual <= 0 or nominal + dm <= 0:
        raise ValueError("insufficient carrier mass")
    first = -nominal * r0
    raw = S - nominal * (s0 + np.outer(r0, r0))
    positive(raw - np.outer(first, first) / residual)
    first += (nominal + dm) * r1
    raw += (nominal + dm) * (s0 + np.outer(r1, r1))
    return w + dm, c + first / (w + dm), raw - np.outer(first, first) / (w + dm)


def reset(s, seed, spec):
    m = s.m
    if "body_iquat" not in s.base:
        s.base["body_iquat"] = m.body_iquat.copy()
    s.reset(seed, seed % 4)
    rot = s.d.xmat.reshape(-1, 3, 3).copy()
    origin = s.d.xpos.copy()
    b = s.base
    w = b["body_mass"].copy()
    c = b["body_ipos"].copy()
    I = b["body_inertia"]
    principal = 0.5 * I.sum(axis=1, keepdims=True) - I
    local = rot.transpose(0, 2, 1) @ s.d.ximat.reshape(-1, 3, 3)
    S = (local * principal[:, None, :]) @ local.transpose(0, 2, 1)

    def vec(i, mm):
        return 0.001 * (rot[i].T @ mm)

    rng = np.random.default_rng([seed, 820])
    p = dict(spec)
    if spec.get("randomMass"):
        a = rng.uniform(-1, 1, 5)
        p.update(
            head=1000 * w[10] * 0.2 * a[0],
            left=10 * a[1],
            thighFoot=5 * a[2],
            thighShin=5 * a[3],
            shinFoot=5 * a[4],
        )
    dw = p.get("head", 0.0) * 0.001
    w[10] += dw
    w[1] -= dw
    change = w[L].sum() * 0.01 * p.get("left", 0.0)
    w[L] *= 1 + change / w[L].sum()
    w[R] *= 1 - change / w[R].sum()
    for a, d, key in [(4, 6, "thighFoot"), (4, 5, "thighShin"), (5, 6, "shinFoot")]:
        q = 0.001 * p.get(key, 0.0)
        w[[a, a + 9]] -= q
        w[[d, d + 9]] += q
    for name, group in GROUPS.items():
        delta = np.array([p.get(name + a, 0.0) for a in "xyz"])
        for i in group:
            c[i] += vec(i, delta)
    if np.min(w[1:]) <= 0:
        raise ValueError("mass")
    ratios = w[1:] / b["body_mass"][1:]
    S[1:] *= ratios[:, None, None]
    # Independent streams make combined interventions exactly factorial.
    if spec.get("randomCOM"):
        rg = np.random.default_rng([seed, 821])
        for i in [1, 10, *LEGS]:
            c[i] += vec(i, rg.uniform(-1, 1, 3) * (5 if i in [1, 10] else 3))
    changed = set()
    if spec.get("inertia"):
        rg = np.random.default_rng([seed, 822])
        for i in range(1, len(w)):
            T = local[i] @ np.diag(rg.uniform(0.9, 1.1, 3)) @ local[i].T
            S[i] = T @ S[i] @ T.T
            changed.add(i)
    if spec.get("equipment"):
        rg = np.random.default_rng([seed, 823])
        p.update(
            battery=rg.uniform(-0.2, 0.2),
            bx=rg.uniform(-10.0, 10.0),
            extra=rg.uniform(-1.0, 1.0),
        )
    if "battery" in p or "bx" in p:
        dm = 0.060 * p.get("battery", 0)
        w[1], c[1], S[1] = translate(
            w[1],
            c[1],
            S[1],
            dm,
            np.zeros(3),
            vec(1, [p.get("bx", 0), 0, 0]),
            0.060,
            0.012,
        )
        # Put the compensating mass at the carrier's original COM, preserving first moment.
        r = c[1] - b["body_ipos"][1]
        w[1] -= dm
        S[1] -= dm * (1 + dm / w[1]) * np.outer(r, r)
        c[1] += dm * r / w[1]
        changed.add(1)
    if "extra" in p:
        # 8 g optics on head, 5 g wiring and shell on trunk. No added net mass.
        e = p["extra"]
        for i, mass, off in [(10, 0.008, [25, 20 * e, 7]), (1, 0.005, [-8, 24 * e, 6])]:
            w[i], c[i], S[i] = translate(
                w[i], c[i], S[i], 0, np.zeros(3), vec(i, off), mass, 0.006
            )
            changed.add(i)
    positive(S[1:])
    m.body_mass[:] = w
    m.body_ipos[:] = c
    m.body_inertia[1:] = I[1:] * ratios[:, None]
    full = S.trace(axis1=1, axis2=2)[:, None, None] * E - S
    for i in changed:
        eig, Q = np.linalg.eigh(full[i])
        if np.linalg.det(Q) < 0:
            Q[:, 0] *= -1
        m.body_inertia[i] = eig
        mj.mju_mat2Quat(m.body_iquat[i], np.ascontiguousarray(Q.ravel()))
    s.w.reset(Case())
    s.d = d = s.w.d
    expected = origin + np.einsum("ijk,ik->ij", rot, c)
    com = w @ expected / w.sum()
    A = d.ximat.reshape(-1, 3, 3)
    tensors = (A * m.body_inertia[:, None, :]) @ A.transpose(0, 2, 1)
    offset = expected - com
    cov = (offset * w[:, None]).T @ offset
    assembly = tensors.sum(axis=0) + E * cov.trace() - cov
    err = np.array(
        [
            abs(m.body_mass.sum() - 0.82),
            abs(m.body_subtreemass[1] - 0.82),
            abs(d.subtree_com[1] - com).max(),
            abs(d.xipos[1:] - expected[1:]).max(),
            abs(tensors - rot @ full @ rot.transpose(0, 2, 1)).max(),
        ]
    )
    if not np.all(err < 1e-11):
        raise ValueError(err)
    return {
        "g": w.sum() * 1000,
        "com_mm": 1000 * com,
        "tensor": assembly,
        "mass_g": w * 1000,
        "ipos_mm": c * 1000,
        "principal": m.body_inertia.copy(),
        "iquat": m.body_iquat.copy(),
        "residual": err,
    }
