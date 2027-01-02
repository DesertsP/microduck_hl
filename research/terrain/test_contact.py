"""Offline bench for the same C contact patch used in the terrain runner.

Run from the repository root: python -m terrain.test_contact
Use --save to create (never replace) terrain/evidence/contact.json.
"""
import argparse
import ctypes as ct
import json
from pathlib import Path

import mujoco as mj
import numpy as np

from sim import native
from sim.frozen_env import Case, Config, Sim, inputs
from .contact import FIELDS, profile, restore, source


def make_bench(rt):
    """Constrain the actual left collision mesh to level translation and yaw."""
    w = rt.sim.w
    w.reset(Case())
    g = w.feet[0]
    m = w.m
    mesh = m.geom_dataid[g]
    start = m.mesh_vertadr[mesh]
    verts = m.mesh_vert[start:start + m.mesh_vertnum[mesh]]
    world = verts @ w.d.geom_xmat[g].reshape(3, 3).T
    vertex = " ".join(map(str, world.ravel()))
    # Fixed effective mass decouples the test load from the contact inertia.
    xml = f"""<mujoco>
      <option timestep=".005" integrator="implicitfast" iterations="30"
              ls_iterations="50" cone="pyramidal" impratio="1"/>
      <asset><mesh name="sole" vertex="{vertex}"/></asset>
      <worldbody><geom type="plane" size="1 1 .1"/>
        <body><inertial pos="0 0 0" mass=".41" diaginertia=".0001 .0001 .0002"/>
          <joint type="slide" axis="0 0 1"/>
          <joint type="slide" axis="1 0 0"/>
          <joint type="hinge" axis="0 0 1"/>
          <geom type="mesh" mesh="sole" priority="1"/>
        </body>
      </worldbody>
    </mujoco>"""
    return mj.MjModel.from_xml_string(xml), -float(world[:, 2].min())


def compile_probe():
    code = native.ENGINE.read_text(encoding="utf8")
    prefix = code[:code.index("API int inspect")]
    patch = r"""
    API double probe(mjModel*m,mjData*d,Config*c,const double*p,int i){
        contact_patch(m,d,c,p,i);
        return exposure(m,d,c,p,i);
    }
    """
    lib = ct.CDLL(str(native.compile_text("contact_probe", prefix + source() + patch, True)))
    lib.probe.argtypes = [ct.c_void_p] * 4 + [ct.c_int]
    lib.probe.restype = ct.c_double
    return lib.probe


def cycle(m, z0, patch, p, load, lateral=0., yaw=0., dt=.005):
    c = Config()
    c.feet[:] = [1, 1]
    c.ground[:] = np.ones(6)
    c.compliance[:] = [.020] * 3
    m.opt.timestep = dt
    d = mj.MjData(m)
    d.qpos[0] = z0
    mj.mj_forward(m, d)
    ticks = round(.020 / dt)
    log = []
    for i in range(110):
        patch(m._address, d._address, ct.byref(c), p.ctypes.data, 0)
        d.qfrc_applied[0] = .41 * 9.81 - (load if i < 70 else 2.)
        d.qfrc_applied[1:] = [lateral, yaw] if 60 <= i < 70 else [0., 0.]
        for _ in range(ticks):
            mj.mj_step(m, d)
            log.append([1000 * (z0 - d.qpos[0]), 1000 * d.qpos[1],
                        np.rad2deg(d.qpos[2]), d.qfrc_constraint[0]])
    data = np.array(log)
    if d.warning.number.any() or not np.isfinite(data).all():
        raise ArithmeticError("non-finite or MuJoCo warning")
    hold = data[50*ticks:60*ticks]
    steady = float(hold[:, 0].mean())
    force_error = float(abs(hold[:, 3].mean() - load))
    if force_error > .01 or np.ptp(hold[:, 0]) > .025:
        raise ArithmeticError(f"unsettled under {load} N, {p!r}, force error={force_error}")
    tail = data[70*ticks:, 0]
    residual = float(np.mean(tail[-10*ticks:]))
    time_ms = None
    if load > 2 and not (lateral or yaw):
        left = np.flatnonzero(abs(tail - residual) > .05 * (steady - residual))
        if len(left) and left[-1] >= len(tail)-10*ticks:
            raise ArithmeticError("unfinished unloading response")
        time_ms = float(((left[-1]+2) if len(left) else 1) * dt * 1e3)
    return dict(load_N=load, shear_N=lateral, torque_Nm=yaw,
                steady_mm=steady, max_mm=float(data[:, 0].max()),
                unloading_2N_mm=residual, settle_95_ms=time_ms,
                drift_200ms_mm=float(data[70*ticks-1, 1]-data[60*ticks-1, 1]),
                turn_200ms_deg=float(data[70*ticks-1, 2]-data[60*ticks-1, 2]),
                force_error_N=force_error)


def check_edge(rt, patch):
    s = rt.sim
    restore(s)
    s.reset()
    def weight(p, i):
        return patch(s.m._address, s.d._address, ct.byref(s.c), p.ctypes.data, i)
    edge = float(s.d.geom_xpos[s.w.feet[0], 0])
    w = np.array([weight(profile("enter", edge=edge-dx), 0)
                  for dx in [-.04, -.01, 0., .01, .04]])
    rev = np.array([weight(profile("exit", edge=edge-dx), 0)
                    for dx in [-.04, -.01, 0., .01, .04]])
    assert (w[0], w[2], w[-1]) == (0., .5, 1.) and np.all(np.diff(w)>0.)
    assert np.allclose(rev, 1.-w)
    assert [weight(profile("split"), i) for i in range(2)] == [1., 0.]
    assert [weight(profile("exit", edge=0., axis="y"), i) for i in range(2)] == [0., 1.]
    # A single spatial field must differ between soles without consulting the leg label.
    for i in range(2):
        weight(profile("patch", phase=.9), i)
    assert abs(np.diff(s.m.geom_solref[s.w.feet, 0])[0]) > .001
    restore(s)
    return w.tolist()


def wood_identity(rt):
    """Substitute only the per-foot loop in a disposable build of the frozen engine."""
    code = native.ENGINE.read_text(encoding="utf8")
    a = code.index("    for(i=0;i<2;i++){", code.index("API int rollout"))
    b = code.index("    double limit", a)
    code = code[:a] + "    for(i=0;i<2;i++)contact_patch(m,d,c,bench_profile,i);\n" + code[b:]
    code = code.replace("} Config;", """} Config;
       static double bench_profile[12];
       API void load_probe(double*p){memcpy(bench_profile,p,sizeof(bench_profile));}
    """ + source())
    lib = native.compile_text("probe_wood", code, True)
    other = Sim(rt.physics, lib, native.shared_library())
    other.lib.load_probe.argtypes = [ct.c_void_p]
    other.lib.load_probe.restype = None
    total = 0
    for seed in [0, 9600071, 9600072, 9600073, 9600074]:
        x = inputs(seed, "short", .2, noise=bool(seed))[0]
        rt.sim.reset(seed, seed % 4)
        reference = rt.sim.run(rt.lib.control, x, rt.params)
        for p in [profile("patch", seed, mu=.86, torsion=.008), profile("wood", seed)]:
            restore(other)
            other.reset(seed, seed % 4)
            other.lib.load_probe(p.ctypes.data)
            y = other.run(rt.lib.control, x, rt.params)
            assert not other.d.warning.number.any() and np.isfinite(y).all()
        assert reference.shape == y.shape and reference.tobytes() == y.tobytes()
        total += len(y)
    return total


def test_contact():
    results()


def results():
    rt = native.Runtime()
    patch = compile_probe()
    m, z0 = make_bench(rt)
    profiles = dict(wood=profile(), mild=profile("mat", strength=.65),
                    mat=profile("mat"), deep=profile("mat", strength=1.3),
                    thin=profile("mat", thickness=.006),
                    low_grip=profile("mat", mu=.7), twist=profile("mat", torsion=.012))
    curves = {}
    for name, p in profiles.items():
        rows = [cycle(m, z0, patch, p, f) for f in [2., 4., 8., 16.]]
        assert np.all(np.diff([r["steady_mm"] for r in rows]) > 0.)
        curves[name] = rows
    assert np.all(np.diff([curves[k][1]["steady_mm"]
                           for k in ["wood", "mild", "mat", "deep"]]) > 0.)
    ramp = []
    for on in [True, False]:
        p = profile("mat", strength=1.65, thickness=.006, backing=on)
        ramp.append(cycle(m, z0, patch, p, 40.))
    assert ramp[0]["steady_mm"] < ramp[1]["steady_mm"] < 6.
    assert ramp[0]["max_mm"] < ramp[1]["max_mm"]
    overshoot = cycle(m, z0, patch, profile("mat", strength=1.65, thickness=.004), 40.)
    damping = {str(dr): cycle(m, z0, patch, profile("mat", damping=dr), 8.)
               for dr in [.90, 1., 1.10]}
    small_shear = {k: cycle(m, z0, patch, profiles[k], 4., lateral=.8)
                   for k in ["wood", "mat", "low_grip"]}
    shear = {k: cycle(m, z0, patch, profiles[k], 4., lateral=3.1)
             for k in ["wood", "mat", "low_grip"]}
    assert shear["low_grip"]["drift_200ms_mm"] > shear["mat"]["drift_200ms_mm"]
    turn = {k: cycle(m, z0, patch, profiles[k], 4., yaw=.05)
            for k in ["mat", "twist"]}
    assert turn["twist"]["turn_200ms_deg"] < turn["mat"]["turn_200ms_deg"]
    steps = {k: cycle(m, z0, patch, profiles[k], 8., dt=.0025)
             for k in ["wood", "mat", "deep", "thin"]}
    for k, row in steps.items():
        assert abs(row["steady_mm"]-curves[k][2]["steady_mm"]) < .05
    randomized = {}
    for name, strength in [("mild", .65), ("mat", 1.), ("deep", 1.3), ("patch", 1.)]:
        kind = "patch" if name == "patch" else "mat"
        samples = []
        for seed in range(9600075, 9600107):
            p = profile(kind, seed, strength=strength)
            assert np.array_equal(p, profile(kind, seed, strength=strength))
            r = cycle(m, z0, patch, p, 8.)
            samples.append([seed, r["steady_mm"], r["max_mm"], r["settle_95_ms"]])
        randomized[name] = samples
    return {"mujoco": mj.__version__, "dt_s": .005,
            "profiles": {k: dict(zip(FIELDS, p.tolist())) for k, p in profiles.items()},
            "curves": curves, "backing_on_off": ramp, "thin_extreme": overshoot,
            "damping": damping, "small_shear": small_shear, "shear": shear,
            "yaw": turn, "half_dt": steps, "boundary_weights": check_edge(rt, patch),
            "randomized_seed_steady_mm_max_mm_settle_ms": randomized,
            "identical_wood_frames": wood_identity(rt)}


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--save", action="store_true")
    args = parser.parse_args()
    result = results()
    out = json.dumps(result, indent=2, allow_nan=False) + "\n"
    if args.save:
        path = Path(__file__).parent / "evidence" / "contact.json"
        path.parent.mkdir(exist_ok=True)
        with path.open("x", encoding="utf-8", newline="\n") as f:
            f.write(out)
    print(out)
