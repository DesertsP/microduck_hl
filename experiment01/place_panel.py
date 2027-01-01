"""Paired kick aftermath and exploratory takeoff comparison."""

import sys

from . import extra_panels as extra
from . import place
from . import skill_panel as panel
from . import skill_select as sel


def init(group):
    panel.sim = panel.Arena()
    f = extra.tumble.build()
    panel.actors = {}
    for name in ("kick_left", "kick_right"):
        a = {
            k: (f, sel.get(name, k)) for k in ("kickL01_60", "kickL02_72", "kickR02_78")
        }
        for d in group.split(","):
            for _, label, p in sel.shortlist(d, 10):
                a[label] = (f, place.params(name, p))
        panel.actors[name] = a
    for name, k, p in sel.shortlist("jump04", 7):
        panel.actors.setdefault(name, {})[k] = (f, extra.resolve(name, k))
    for name in ["hop_stable"]:
        for g in (65, 79):
            k = f"jump02_{g}"
            panel.actors[name][k] = (f, sel.get(name, k))


if __name__ == "__main__":
    panel.init = init
    panel.trial = extra.trial
    panel.run(*sys.argv[1:3], *map(int, sys.argv[3:]))
