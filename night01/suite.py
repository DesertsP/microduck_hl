"""Pair identical worlds. Only reads an explicit, disclosed schedule, never the vault.
Usage: suite OUT PACKAGE SCHEDULE JOBS. Development and locked evaluation use the same workers."""

import os

os.environ["OPENBLAS_NUM_THREADS"] = "1"
import hashlib, json, sys, time
from pathlib import Path
from collections import Counter, defaultdict
from concurrent.futures import ProcessPoolExecutor
import numpy as np

from . import frozen, omni, revision, score
from .simulator import Sim, inputs, deadline


def sha(a):
    return hashlib.sha256(a).hexdigest()


def uniform(s, x):
    dig = hashlib.sha256(x.tobytes())
    for k, _ in s.c._fields_:
        if k not in {"scale", "head", "legs"}:
            dig.update(np.array(getattr(s.c, k), dtype=float).tobytes())
    for v in [*s.base, s.d.qpos, s.d.qvel]:
        a = getattr(s.m, v) if isinstance(v, str) else v
        dig.update(a.tobytes())
    return dig.hexdigest()


def start(directory, output):
    global lib, data, package, sim, out, ext
    package = Path(directory)
    lib, data = frozen.open_package(package)
    sim = Sim()
    out = Path(output)
    ext = {}


def diagnostic(case, label, r, y, x=None):
    # First example of each outcome in each worker. Never condition scoring or
    # subsequent controller behavior on which examples have already been saved.
    if label != "code" or not case["archive"]:
        return
    kind = "pass" if r.get("confirmed", r["success"]) else "failure"
    if r.get("hard"):
        kind = "fall" if "fall" in r["hard"] else "hard"
    elif r.get("mask"):
        kind = "flag"
    key = (case["group"], kind)
    cache = ext.setdefault("_diagnostic",set())
    if key in cache:
        return
    folder = out / "diagnostics"
    if not folder.is_dir():
        return
    z={"y":y}
    if x is not None:
        z["input"]=x[:len(y)]
    with (folder/(case["id"]+".npz")).open("xb") as f:
        np.savez(f,**z)
    cache.add(key)


def record(key, pol, y):
    # Store requested targets as float64. Clipped targets are reproduced exactly by
    # copying them and replacing the listed cells. Keep hashes for both matrices.
    pre = np.ascontiguousarray(y[:, 64:78])
    post = np.ascontiguousarray(y[:, 78:92])
    dif = np.flatnonzero(pre.ravel() != post.ravel())
    path = out / "traces" / (key + "_" + pol + ".bin")
    vals = np.empty(len(dif), [("index", "<u4"), ("value", "<f8")])
    vals["index"], vals["value"] = dif, post.ravel()[dif]
    with path.open("xb") as f:
        pre.tofile(f)
        vals.tofile(f)
    return dict(
        request_sha=sha(pre),
        protected_sha=sha(post),
        file=path.name,
        replacements=len(dif),
    )


def check_trace(file, r):
    size = r["ticks"] * 14
    buf = Path(file).read_bytes()
    assert len(buf) == size * 8 + r["replacements"] * 12
    a = np.frombuffer(buf, dtype="<f8", count=size).copy()
    assert sha(a) == r["request_sha"]
    b = np.frombuffer(buf, dtype=[("index", "<u4"), ("value", "<f8")], offset=a.nbytes)
    assert len(b) == r["replacements"]
    assert np.all(b["index"][1:] > b["index"][:-1])
    a[b["index"]] = b["value"]
    assert sha(a) == r["protected_sha"]


class Capture:
    """Expose the returned trajectory to the recorder, never to the actor."""

    def run(self, *args, **kw):
        self.latest = super().run(*args, **kw)
        return self.latest


def attach(case, r, label, arena):
    y = arena.latest
    r.update(ticks=len(y), trajectory=sha(y))
    if case["archive"]:
        r.update(record(case["id"], label, y))


def monitor(y, task, at0, s):
    m = dict(
        jump=float(abs(np.diff(y[:, 64:78], axis=0)).max(initial=0)),
        eff_jump=float(abs(np.diff(y[:, 78:92], axis=0)).max(initial=0)),
        trajectory=sha(y),
        lag=int(s.c.lag),
        imu=int(s.c.imu_lag),
        voltage=float(s.c.voltage),
        mass=float(s.m.body_mass.sum()),
        ground=list(s.c.ground),
        compliance=list(s.c.compliance),
    )
    if task == "stand":
        load = y[:, 7:9]
        foot = s.d.geom_xpos[s.w.feet, :2]
        m.update(
            slip_all=y[:, 11:13].sum(0).tolist(),
            foot_net=np.linalg.norm(foot - at0, axis=1).tolist(),
            foot_net_xy=(foot - at0).tolist(),
            base_net=float(np.linalg.norm(y[-1, :2])),
            contacts=np.count_nonzero(np.diff(load > 0.2, axis=0), axis=0).tolist(),
            load95=np.percentile(load, 95, axis=0).tolist(),
            rms_speed=float(np.sqrt(np.mean(y[:, 36:50] ** 2))),
            rms_demand=float(
                np.sqrt(np.mean((y[:, 78:92] - np.array(s.c.home) - y[:, 22:36]) ** 2))
            ),
            jitter=float(np.sqrt(np.mean(np.diff(y[:, 78:92], axis=0) ** 2)))
            if len(y) > 1
            else None,
        )
    if task == "long":
        m.update(zones=[int(np.sum((y[:, 13:15] >= d).all(1))) for d in (3.0, 7.0)])
    return m


def main_pair(case):
    family, i, task, vx = case["family"], case["seed"], case["task"], case["vx"]
    if task == "omni":
        x, st = omni.generate(i, case["command"])
    else:
        x, st = inputs(i, task, vx, noise=True)
    rows = []
    for label in case["policies"]:
        if label == "code":
            actor, p = lib.control, data
        else:
            actor, p = ("fixed" if label == "fixed" else "onnx"), None
        profile = "export" if label in ("code", "fixed") else label
        c = sim.reset(i, family, profile)
        at0 = sim.d.geom_xpos[sim.w.feet, :2].copy()
        tag = uniform(sim, x)
        y = sim.run(actor, x, p, stopx=10 if task == "long" else 0)
        r = omni.assess_motion(y, st) if task == "omni" else score.assess(y, task, st)
        r.update(
            task=task,
            seed=i,
            vx=vx,
            family=family,
            policy=label,
            profile=profile,
            pair=tag,
            schedule=case["id"],
            group=case["group"],
            command=case.get("command"),
            applied=[c.scale, c.head, c.legs],
            ticks=len(y),
        )
        r.update(monitor(y, task, at0, sim))
        if label == "code":
            r.update(phase=int(sim.state[0]), reason=int(sim.state[9]))
        r = revision.dual(r)
        if case["archive"]:
            r.update(record(case["id"], label, y))
        diagnostic(case,label,r,y,x)
        rows.append(r)
    assert len({r["pair"] for r in rows}) == 1
    return rows


def aux_pair(case):
    from . import extra_panels, route, seated_start, skills, skill_panel
    from .arena import Arena

    if "arena" not in ext:
        class RecordedArena(Capture, Arena):
            pass
        ext["arena"] = RecordedArena()
        ext["act"] = frozen.test_library(package).simulate_action
        ext["pre"] = seated_start.prefix()
        fn = skills.build()
        ext["refs"] = {
            n: (skills.reference(n, fn), skills.base(n)) for n in skill_panel.REF
        }
    a = ext["arena"]
    seed = case["seed"]
    world = case["world"]
    name = case["command"]
    rows = []
    for label in case["policies"]:
        if label == "code":
            if name not in ext:
                ext[name] = frozen.slot_args(data, name)
            f, p = ext["act"], ext[name]
        else:
            f, p = ext["refs"]["sitstand" if name == "from_seated" else name]
        if name == "from_seated":
            r = seated_start.evaluate(
                a,
                ext["pre"],
                (f, p, "package" if label == "code" else "ref"),
                seed,
                world,
            )
            attach(case, r, label, a)
        else:
            y, r = skills.evaluate(a, f, p, name, seed, world, "export")
            r = extra_panels.more(a, name, y, r)
            if label == "code" and a.state[950] > 0:
                r["hard"].append("lockout")
                r["success"] = False
                r.update(reason=int(a.state[9]), at=int(a.state[950]) - 1)
            if label == "code":
                r["finished"] = bool(a.state[902])
                if not r["finished"] and "lockout" not in r["hard"]:
                    r["errors"].append("unfinished")
                    r["success"] = False
            r.update(route.events(y, name, 50 + skills.DURATION[name]))
            r["trajectory"] = sha(y)
            if case["archive"]:
                r.update(record(case["id"], label, y))
        r.update(
            task="skill",
            family=case["family"],
            seed=seed,
            skill=name,
            world=world,
            policy=label,
            group=case["group"],
            schedule=case["id"],
            profile=[a.c.scale, a.c.head, a.c.legs],
        )
        diagnostic(case,label,r,a.latest)
        rows.append(r)
    if name == "from_seated":
        assert len({r["prefix"] for r in rows}) == 1
    return rows


def recover(case):
    from . import getup_grid as g

    if "rise" not in ext:
        class RecordedRise(Capture, g.Rise):
            pass
        g.sim = RecordedRise()
        g.fn = frozen.test_library(package).simulate_guard
        params = np.r_[data, np.full(500, 127.0)]
        params[3] = len(data)
        g.packets = {"code": params}
        ext["rise"] = True
    (r,) = g.one((case["seed"], case["command"], case["world"], case["mode"]))
    attach(case, r, "code", g.sim)
    diagnostic(case,"code",r,g.sim.latest)
    r.update(
        task="recovery",
        schedule=case["id"],
        family=case["family"],
        group=case["group"],
        policy="code",
    )
    return [r]


def evaluate(case):
    deadline()
    if case["task"] in ("skill", "recovery"):
        assert case["seed"] % 4 == case["family"]
        return (recover if case["task"] == "recovery" else aux_pair)(case)
    return main_pair(case)


def run(key, directory, schedule, jobs):
    base = Path("runs") / key
    base.mkdir(exist_ok=False)
    (base / "traces").mkdir()
    (base / "diagnostics").mkdir()
    spec = json.loads(Path(schedule).read_bytes())
    cases = spec["cases"]
    assert len(set(t["id"] for t in cases)) == len(cases)
    assert all(t["id"].isalnum() and t["id"].isascii() for t in cases)
    assert spec["package"] == frozen.digest(Path(directory) / "manifest.json")
    (base / "design.json").write_bytes(Path(schedule).read_bytes())
    t = time.monotonic()
    n = 0
    groups = defaultdict(Counter)
    with (
        ProcessPoolExecutor(
            jobs, initializer=start, initargs=(directory, base)
        ) as pool,
        (base / "stats.jsonl").open("x") as f,
    ):
        for j, rows in enumerate(pool.map(evaluate, cases)):
            for r in rows:
                a = groups[r["group"] + "/" + r["policy"]]
                a["n"] += 1
                a["pass"] += int(r.get("confirmed", r["success"]))
                a["hard"] += int(bool(r.get("hard", [])))
                a.update(r.get("errors", []) + r.get("hard", []))
                n += 1
                f.write(json.dumps(r, allow_nan=False) + "\n")
            if j % 64 == 0:
                f.flush()
                print(j, len(cases), n, round(time.monotonic() - t, 2), flush=True)
    (base / "summary.json").write_text(json.dumps(groups, indent=1))
    print("done", n, round(time.monotonic() - t, 2), flush=True)


if __name__ == "__main__":
    run(*sys.argv[1:4], int(sys.argv[4]))
