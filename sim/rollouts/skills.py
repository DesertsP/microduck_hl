"""Code-only standalone skills and four-way recovery dispatcher."""

from __future__ import annotations

import ctypes as ct
import hashlib
from typing import Any

import numpy as np

from policies.verify import NIGHT01_DIR, load_night01_freeze_lock, verify_file_sha256

from ..compiler import compile_source
from ..paths import SIM_DIR, SIM_ENGINE_DIR
from . import skills_env as env

SKILLS = (
    "sitstand",
    "crouch",
    "idle_chest",
    "ground_pick",
    "kick_left",
    "kick_right",
    "hop_stable",
    "roulade",
    "from_seated",
)
RISES = {f"rise_{side}": side for side in ("front", "back", "left", "right")}
MODES = (
    "floor",
    "lift",
    "push1",
    "push3",
    "push5",
    "push7",
    "block",
    "release",
    "missing",
    "interrupted",
    "stale",
    "write",
    "checksum",
    "deadline",
)
WORLDS = tuple(env.cases())
SEAT_SHA = "5d30faa7edc28ccd8a0d91940a8e29b84015541c7710f8182db22858b9bd13de"

# Match seating.py::build's tick offset for the load3-2 seated-start fixture (150 ticks).
PRELUDE = """
API int make_seat(const double*p,double*s,const double*o,double*u){
    int t=(int)s[100]++-50;
    return skill_tick(p,s,t,o,u);
}
"""


class SkillsRunner:
    """Runs the 8 standalone skills, seated start, and 4-way recovery for ``night01_main``."""

    def __init__(self, session: Any) -> None:
        lock_files = load_night01_freeze_lock()["files"]
        for name in ("arena.c", "fixture.h"):
            verify_file_sha256(
                SIM_ENGINE_DIR / name,
                lock_files["sim/engine/" + name],
                allow_lf_fallback=True,
            )
        if tuple(session.manifest["slots"]) != SKILLS[:-1]:
            raise ValueError("Unexpected skill slot order")
        code = (NIGHT01_DIR / "controller.c").read_text("utf-8")
        fixture = (SIM_ENGINE_DIR / "fixture.h").read_text("utf-8")
        self.driver = ct.CDLL(str(compile_source("skills", code + "\n" + fixture + PRELUDE)))
        self.rise = env.Rise(session.physics)
        self.arena: Any = None
        self.params = np.empty(len(session.params) + 500)
        self.params[:-500] = session.params
        self.params[-500:] = 127.0
        self.physics = session.physics
        self.model: Any = None

    def simulate(self, case: dict[str, Any], preview: Any) -> dict[str, Any]:
        seed, name, world = case["seed"], case["command"], case["world"]
        if case["family"] != seed % 4:
            raise ValueError("The skill schedule uses family = seed % 4")
        if world not in WORLDS:
            raise ValueError("Unknown skill world")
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
                base = np.frombuffer(
                    verify_file_sha256(SIM_DIR / "seat.bin", SEAT_SHA), dtype="<f8"
                )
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
        row.update(
            task=case["task"],
            ticks=len(y),
            trajectory=hashlib.sha256(y).hexdigest(),
            actuator_ms=round(sim.c.lag * 5),
            imu_ms=round(sim.c.imu_lag * 20),
            mass_g=round(float(sim.m.body_mass[:16].sum() * 1000), 4),
        )
        sim.preview = None
        self.model = sim.m
        return {"code": row}
