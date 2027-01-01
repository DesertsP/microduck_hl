"""Fixed angular reserve inside controller outputs, including mirrored ankle offsets.
The simulator still compares every request with the unchanged hardware/XML intersection."""

import os

os.environ["OPENBLAS_NUM_THREADS"] = "1"
import sys, json, time
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path
from . import direction, frozen, seated_start, skills, extra_panels, skill_panel
from .arena import Arena
from .simulator import deadline


def inject(text, mm):
    if not mm:
        return text
    if mm not in (20, 36, 55):
        raise ValueError(mm)
    # Conservative outward rounding of offsets toward zero, radians relative to HOME.
    helper = """
static void inside(double*s,double*u,double scale){
    static const double lo[14]={-.436,-.296,-1.112,-1.565,-1.674,-1.919,-1.919,-2.966,-.348,-.523,-.470,-2.028,-1.575,-.768};
    static const double hi[14]={.523,.470,2.028,1.575,.768,.697,1.221,2.966,.348,.436,.296,1.112,1.565,1.674};
    const double gap=RESERVE_VALUE;
    for(int j=0;j<14;j++){
        double z=u[j]*scale;
        if(z<lo[j]+gap || z>hi[j]-gap){
            double next=bound(z,lo[j]+gap,hi[j]-gap);
            double diff=fabs(z-next);
            if(diff>s[799])s[799]=diff;
            s[800+j]+=1.;
            u[j]=next/scale;
        }
    }
}
""".replace("RESERVE_VALUE", str(mm * 0.001))
    anchor = "API int duck_step("
    last = "    return APPLIED;\n}\n/* The basic simulator ABI"
    act = "    if(t<(int)q[0]+100)"
    for token in (anchor, last, act):
        assert text.count(token) == 1
    return (
        text.replace(anchor, helper + anchor)
        .replace(last, "    inside(s,u,1.);\n" + last)
        .replace(act, "    inside(s,u,q[5]);\n" + act)
    )


def init(folder):
    global s, pre, actors
    s = Arena()
    path = Path(folder)
    pre = seated_start.prefix()
    import numpy as np

    data = np.fromfile(path / "constants.bin", dtype="<f8")
    text = (path / "controller.c").read_text(encoding="ascii")
    actors = {}
    for gap in (0, 20, 36, 55):
        fn = direction.library(
            inject(text, gap) + "\n" + (frozen.HERE / "fixture.h").read_text(),
            "reserve",
        ).simulate_action
        actors[str(gap)] = (fn, data.copy())


def trial(arg):
    i, w, name = arg
    rows = []
    for label, (fn, p) in actors.items():
        p[3] = 9 if name == "from_seated" else frozen.SLOTS.index(name) + 1
        if name == "from_seated":
            r = seated_start.evaluate(s, pre, (fn, p, "package"), i, w)
        else:
            y, r = skills.evaluate(s, fn, p, name, i, w)
            r = extra_panels.more(s, name, y, r)
            if s.state[950]:
                r["hard"].append("lockout")
                r["success"] = False
        r.update(
            label=label,
            skill=name,
            profile="export",
            world=w,
            seed=i,
            interventions=s.state[800:814].tolist(),
            max_trim=float(s.state[799]),
        )
        rows.append(r)
    return rows


def run(out, folder, first, n, jobs):
    root = Path("runs") / out
    root.mkdir(exist_ok=False)
    names = [
        "sitstand",
        "from_seated",
        "ground_pick",
        "kick_left",
        "kick_right",
        "roulade",
        "hop_stable",
    ]
    tasks = [
        (i, w, name)
        for i in range(first, first + n)
        for name in names
        for w in (
            "nominal",
            ["ankleMount+1", "ankleMount-1", "lowSagFloor", "joint_mix"][i % 4],
        )
    ]
    rows = []
    t = time.monotonic()
    with (
        ProcessPoolExecutor(jobs, initializer=init, initargs=(folder,)) as pool,
        (root / "stats.jsonl").open("x") as f,
    ):
        for j, b in enumerate(pool.map(trial, tasks)):
            rows.extend(b)
            for r in b:
                f.write(json.dumps(r) + "\n")
            if j % 128 == 0:
                deadline()
                f.flush()
                print(j, len(tasks), round(time.monotonic() - t, 1), flush=True)
    (root / "summary.json").write_text(
        json.dumps(skill_panel.summarize(rows), indent=1)
    )


if __name__ == "__main__":
    run(*sys.argv[1:3], *map(int, sys.argv[3:]))
