"""Cross-check physical seat support, reaching, inversion and takeoff on new machines."""

import os

os.environ["OPENBLAS_NUM_THREADS"] = "1"
import sys

import numpy as np

from . import skill_panel as panel
from . import skill_select as sel
from . import skill_table, skills, takeoff, tumble


def resolve(name, label):
    if label.startswith("somer"):
        return tumble.make(tumble.base(1), sel.get(name, label))
    if label.startswith("jump04"):
        return takeoff.design(takeoff.base(), sel.get(name, label))
    if label.startswith("load"):
        i, j = map(int, label[4:].split("-"))
        cap, carry, blend, scale = [
            (0.29, 0.25, 17, 1.0),
            (0.36, 0.50, 20, 1.0),
            (0.39, 0.70, 19, 1.0),
            (0.32, 0.33, 13, 0.995),
            (0.35, 0.85, 11, 1.0),
            (0.32, 0.8, 25, 1.0),
            (0.27, 0.65, 14, 1.005),
            (0.42, 0.48, 14, 1.01),
        ][j]
        return skill_table.gains(name, i, cap, scale, carry, blend)
    return sel.get(name, label)


def roster(group):
    out = {}
    for d in group.split(","):
        if d == "sitting":
            name = "sitstand"
            labels = ["seat02_34", "tab2-2", "tab0-1"] + [
                f"load{i}-{j}" for i in range(4) for j in range(8)
            ]
            out[name] = {k: resolve(name, k) for k in labels}
        else:
            for name, label, _ in sel.shortlist(d, 8):
                out.setdefault(name, {})[label] = resolve(name, label)
    return out


def init(group):
    panel.sim = panel.Arena()
    fn = tumble.build()
    panel.actors = {
        name: {k: (fn, v) for k, v in z.items()} for name, z in roster(group).items()
    }


def more(s, name, y, r):
    if "effect" not in r:
        return r
    a = s.trace
    e = r["effect"]
    if name == "sitstand":
        e["loaded"] = int(np.count_nonzero(a[125:150, 14] > 0.2))
        e["force_seat"] = float(np.median(a[125:150, 14]))
        e["feet_seat"] = float(y[125:150, 7:9].sum(1).mean())
    if name == "ground_pick":
        e["reach_ticks"] = skills.streak(
            (a[50:190, 8] <= 0.045) & (a[50:190, 6] - y[50:190, 0] >= 0.055)
        )
        e["min_z"] = float(a[50:190, 8].min())
        e["support"] = int(np.count_nonzero(a[50:190, 14] > 0.2))
    if name == "hop_stable":
        unweighted = np.max(a[50:, 12:15], axis=1) == 0
        e["no_force"] = skills.streak(unweighted)
        e["simultaneous"] = float(a[50:, 17:19].min(1)[unweighted].max(initial=0))
    return r


def trial(arg):
    i, name, w, profile = arg
    out = []
    for label, (f, p) in panel.actors[name].items():
        y, r = skills.evaluate(panel.sim, f, p, name, i, w, profile)
        r = more(panel.sim, name, y, r)
        r.update(seed=i, skill=name, world=w, profile=profile, label=label)
        out.append(r)
    return out


if __name__ == "__main__":
    panel.init = init
    panel.trial = trial
    panel.run(*sys.argv[1:3], *map(int, sys.argv[3:]))
