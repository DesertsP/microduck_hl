"""Code-only action and recovery runs with the frozen simulation fixture."""
import ctypes as ct
import hashlib

import numpy as np

from microduck.integrity import load_night01_freeze_lock
from microduck.paths import ENGINE_CSRC_ROOT

from . import action_env as env
from .native import HERE, PKG, checked, compile_text

SKILLS = ("sitstand", "crouch", "idle_chest", "ground_pick", "kick_left",
          "kick_right", "hop_stable", "roulade", "from_seated")
RISES = {f"rise_{side}": side for side in ("front", "back", "left", "right")}
MODES = ("floor", "lift", "push1", "push3", "push5", "push7", "block", "release",
         "missing", "interrupted", "stale", "write", "checksum", "deadline")
WORLDS = tuple(env.cases())
SEAT_SHA = "5d30faa7edc28ccd8a0d91940a8e29b84015541c7710f8182db22858b9bd13de"
# Match seating.py::build's tick offset. This tiny driver uses the
# same skill_tick logic with the load3-2 initial condition, for 150 ticks only.
PRELUDE = """
API int make_seat(const double*p,double*s,const double*o,double*u){
    int t=(int)s[100]++-50;
    return skill_tick(p,s,t,o,u);
}
"""


class Actions:
    def __init__(self, rt):
        lock_files = load_night01_freeze_lock()["files"]
        for name in ("arena.c", "fixture.h"):
            checked(ENGINE_CSRC_ROOT / name, lock_files["csrc/engine/" + name], allow_lf_fallback=True)
        if tuple(rt.manifest["slots"]) != SKILLS[:-1]:
            raise ValueError("Unexpected skill slot order")
        code = (PKG / "controller.c").read_text("utf8")
        fixture = (ENGINE_CSRC_ROOT / "fixture.h").read_text("utf8")
        self.driver = ct.CDLL(str(compile_text("actions", code + "\n" + fixture + PRELUDE)))
        self.rise = env.Rise(rt.physics)
        self.arena = None
        self.params = np.empty(len(rt.params) + 500)
        self.params[:-500] = rt.params
        self.params[-500:] = 127.
        self.physics = rt.physics

    def simulate(self, case, preview):
        seed, name, world = case["seed"], case["command"], case["world"]
        if case["family"] != seed % 4:
            raise ValueError("The action schedule uses family = seed % 4")
        if world not in WORLDS:
            raise ValueError("Unknown action world")
        p = self.params
        if case["task"] == "recovery":
            if name not in RISES.values() or case["mode"] not in MODES:
                raise ValueError("Unknown recovery scenario")
            sim = self.rise
            sim.preview = preview
            p[3] = len(p) - 500
            row = env.recover(sim, self.driver.simulate_guard, p, seed, name, world, case["mode"])
        else:
            if self.arena is None:
                self.arena = env.Arena(self.physics, self.rise)
            sim = self.arena
            sim.preview = preview
            p[3] = SKILLS.index(name) + 1
            fn = self.driver.simulate_action
            if name == "from_seated":
                starter = ct.cast(self.driver.make_seat, env.Controller)
                base = np.frombuffer(checked(HERE / "seat.bin", SEAT_SHA), dtype="<f8")
                row = env.seated(sim, (starter, base), (fn, p, "package"), seed, world)
            else:
                x, h = sim.prepare(seed, name, world, "export")
                y = sim.run(fn, x, p)
                row = env.more(sim, name, y, env.metrics(sim, name, y, h))
                env.finish(sim, name, y, row)
            row.update(skill=name, world=world, profile=[sim.c.scale, sim.c.head, sim.c.legs])
        y = sim.latest
        if not np.isfinite(y).all() or np.any(y[:, 15].astype(int) & 16):
            raise RuntimeError("Invalid policy output or non-finite simulation")
        row.update(task=case["task"], ticks=len(y), trajectory=hashlib.sha256(y).hexdigest(),
                   actuator_ms=round(sim.c.lag * 5), imu_ms=round(sim.c.imu_lag * 20),
                   mass_g=round(float(sim.m.body_mass[:16].sum() * 1000), 4))
        sim.preview = None
        self.model = sim.m
        return {"code": row}
