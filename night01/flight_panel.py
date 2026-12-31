"""Compare candidates against earlier controls with the same simulation driver."""

import os

os.environ["OPENBLAS_NUM_THREADS"] = "1"
import sys
from . import (
    ball_follow,
    catch,
    extra_panels,
    jump_gain,
    skill_select,
    skill_panel as panel,
)


def init(group):
    panel.sim = panel.Arena()
    fn = catch.build()
    panel.actors = {}
    for d in group.split(","):
        chosen = list(skill_select.shortlist(d, 9))
        if d.startswith("ball"):
            for name, previous in zip(
                ["kick_left", "kick_right"], ["place01_80:8:1", "place01_80:11:6"]
            ):
                lineup = panel.actors.setdefault(name, {})
                lineup[previous] = (fn, catch.params(name, previous))
                for _, key, v in chosen:
                    lineup[key] = (fn, ball_follow.load(name, key))
        elif d.startswith("jump"):
            name = "hop_stable"
            lineup = panel.actors.setdefault(name, {})
            lineup["jump04_45"] = (fn, catch.params(name, "jump04_45"))
            b = jump_gain.up.base()
            for _, key, v in chosen:
                lineup[key] = (fn, jump_gain.params(v, b))
        else:
            raise KeyError(d)


if __name__ == "__main__":
    panel.init = init
    panel.trial = extra_panels.trial
    panel.run(*sys.argv[1:3], *map(int, sys.argv[3:]))
