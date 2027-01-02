"""Pair the original q09 seat and reverse evaluators with a V2 walk callback.

A worker owns a single harness. Its compiled controller, walk state and skill
state are disjoint. Physical state and the delayed actuator history remain
continuous within each episode, including seated waits and missed ticks.
"""
from contextlib import contextmanager
import ctypes as ct
from hashlib import sha256
from pathlib import Path
from unittest.mock import patch

import numpy as np

from experiment01.score import sliding, support, switches
from reverse import run as reverse
from rise import lab as rise
from sim import native
from terrain import bench, contact

OUT = Path("runs/v2/regress")
HERE = Path(__file__).resolve().parent

MONITOR = """
API void tune(const double*k){ (void)k; }
API int adaptive(const double*p,double*s,const double*o,double*u){
    int rc=control(p,s,o,u);
    /* Read causal motion only. The last state slot tests all 4096 doubles. */
    s[4095]+=o[3]*o[3]+o[4]*o[4];
    return rc;
}
"""


def q09_monitor():
    return (native.PKG / "controller.c").read_text(encoding="utf8") + MONITOR


def bridge_source():
    """Only the walk dispatch and its private state change in the R01 host."""
    base = (native.PKG / "controller.c").read_text(encoding="utf8")
    shell = (rise.HERE / "rise.c").read_text(encoding="utf8")
    # R01 stored its walk state in the upper 2048 doubles of the skill array.
    # The V2 callback needs 4096 doubles. Never hand that smaller array to it.
    host = """
typedef int (*WalkStep)(const double*,double*,const double*,double*);
static WalkStep walk_step;
static double *walk_state;
API void bind_walk(WalkStep fn,double*state){
    walk_step=fn;
    walk_state=state;
}
"""
    edits = {
        "memset(s+2048,0,2048*sizeof(double));s[991]=1.;": """
            s[995]=walk_state[3820];
            s[996]=walk_state[3821];
            memset(walk_state,0,4096*sizeof(double));
            s[991]=1.;""",
        "status=duck_step(p,s+2048,o,u,HEALTH);": """
        status=walk_step(p,walk_state,o,u);
        if(status)s[994]=walk_state[9];""",
    }
    for before, after in edits.items():
        if shell.count(before) != 1:
            raise ValueError("R01 host changed, review walk boundary")
        shell = shell.replace(before, after)
    return base + "\n" + host + shell


@contextmanager
def build_cache():
    """Use this study's ignored build cache. Keep native.verify on real inputs."""
    OUT.mkdir(parents=True, exist_ok=True)

    def isolated(fn):
        def wrap(*args, **kwargs):
            with patch.object(native, "HERE", OUT.resolve()):
                return fn(*args, **kwargs)

        return wrap

    compiler = isolated(native.compile_text)
    with (
        patch.object(native, "build", isolated(native.build)),
        patch.object(native, "compile_text", compiler),
        patch.object(bench, "compile_text", compiler),
    ):
        yield


def setup(candidate, knobs):
    with build_cache():
        dll = ct.CDLL(str(native.compile_text("v2_walk", candidate)))
        dll.tune.argtypes = [ct.c_void_p]
        dll.tune.restype = None
        config = np.ascontiguousarray(knobs, dtype=np.float64)
        if config.shape != (12,) or not np.isfinite(config).all():
            raise ValueError("expected twelve finite doubles")
        seat = rise.Lab()
        bridge = ct.CDLL(str(native.compile_text("v2_seat", bridge_source())))
        bridge.configure.argtypes = [ct.c_void_p]
        bridge.configure.restype = None
        bridge.bind_walk.argtypes = [ct.c_void_p, ct.c_void_p]
        bridge.bind_walk.restype = None
        back = bench.Bench(adaptive=False)
        back.policies["candidate"] = dll.adaptive
        return dll, config, seat, bridge, back


def schedule(start, count, panel="full"):
    """The controls match reverse.run and rise.run. All machines are new."""
    if type(start) is not int or start <= 0 or type(count) is not int or not 1 <= count <= 256:
        raise ValueError("positive first seed and count 1..256 required")
    if panel not in {"full", "reverse", "rise", "smoke"}:
        raise ValueError(panel)
    for i in range(count):
        seed = start + i
        if panel == "smoke":
            yield ("reverse", seed, 36, "wood", "base")
            yield ("reverse", seed, "return", "mat", "combo")
            yield ("reverse", seed, "jitter", "enter", "base")
            yield ("rise", seed + 1000, 109, True, "base", "wood")
            yield ("rise", seed + 1000, 109, False, "combo", "wood")
            continue
        if panel != "rise":
            for task in (*reverse.SPEEDS, *reverse.SPECIAL):
                yield ("reverse", seed, task, "wood", "base")
            for task in reverse.CORE:
                for kind in ("mat", "enter"):
                    yield ("reverse", seed, task, kind, "base")
            # Extra machine block for matched single-factor and combined stress.
            if i < 4 * ((3 * count + 31) // 32):
                for task in (34, 36, 80, 160, "jitter", "return", "returnLight"):
                    for kind in ("wood", "mat"):
                        for stress in ("base", "bus", "weak", "zero", "combo"):
                            yield ("reverse_stress", seed + 512, task, kind, stress)
        if panel != "reverse":
            from rise.run import panel as original_panel

            rseed = seed + 1000
            for case in original_panel(rseed):
                yield ("rise", *case)
            for stress in ("base", "weak", "zero", "drop", "combo"):
                yield ("rise", rseed, 109, False, stress, "wood")
            yield ("rise", rseed, 109, False, "base", "split")


class Harness:
    def __init__(self, candidate, knobs):
        self.dll, self.params, self.seat, self.bridge, self.back = setup(candidate, knobs)
        self.original = self.seat.ctrl
        self.buffer = np.zeros(4098)
        self.walk = self.buffer[1:-1]
        run = self.back.sim.run

        def capture(*args, **kwargs):
            self.full = run(*args, **kwargs)
            return self.full

        self.back.sim.run = capture

    @staticmethod
    def crossing(y, mode, spans, x, aux, drops):
        """Describe entry under negative vx. A planned return has its own end side."""
        row = bench.runscore(y, mode, spans, x, aux, drops)
        ysoft = aux[:len(y), :2] > .5
        loaded = y[:, 7:9] > .2
        hard = (loaded & ~ysoft).any(axis=1)
        soft = (loaded & ysoft).any(axis=1)
        i, end, _ = spans[0]
        origin = np.flatnonzero(hard)
        dest = np.flatnonzero(soft[:end] & (np.arange(min(len(y), end)) >= i))
        arrival = None
        if len(origin):
            after = dest[dest > origin[0]]
            if len(after):
                arrival = int(after[0])
        swaps = switches(support(y)[arrival:end]) if arrival is not None else 0
        return_leg = len(spans) == 2
        final_side = bool(hard[-1] and not soft[-1]) if return_leg else bool(soft[-1] and not hard[-1])
        row.update(
            ordered=arrival is not None, arrival=arrival, after_steps=swaps,
            planned_return=return_leg, ended_on_target=final_side,
            cross_complete=bool(row["success"] and swaps and final_side),
        )
        return row

    def reverse_once(self, case, actor):
        # reverse.run expects one process-local lab. Reuse its full scorer,
        # including refusal propagation and first-two-switch diagnostics.
        reverse.lab = self.back
        scorer = self.crossing if case[3] == "enter" else bench.runscore
        with patch.object(reverse, "runscore", scorer):
            r = reverse.rollout(*case[1:], actor)
        s = self.back.sim.state
        r.update(
            refused="invalid" in r["hard"], reason=int(s[9]),
            trigger=int(s[3820]), first_trigger=int(s[3821]) - 1,
            alpha_end=float(s[3800]), audit_hard=[],
            walk_jump=r["jump"], walk_slip_mm=r["slip_mm"],
        )
        return r, self.full

    def seat_once(self, case, actor):
        _, seed, wait, prior, stress, kind = case
        self.buffer.fill(0)
        self.buffer[[0, -1]] = -8501.5
        # DLL globals can be shared if a test process owns multiple harnesses.
        if actor == "candidate":
            self.bridge.bind_walk(self.dll.adaptive, self.walk.ctypes.data)
        self.seat.ctrl = self.original if actor == "code" else self.bridge
        try:
            r, y = self.seat.run(seed, wait, prior, stress, kind, g=rise.BASE)
        finally:
            self.seat.ctrl = self.original
        if not np.all(self.buffer[[0, -1]] == -8501.5):
            raise RuntimeError("walk state overrun")
        s = self.seat.sim.state
        prefix = 230 if prior else 0
        begin = prefix + 150 + wait
        # A missing skill tick delays the handoff once, matching rise.lab.
        drop = stress in ("drop", "combo")
        handoff = begin + 200 + int(drop)
        resumed = bool(s[991])
        pre_count = int(s[995] if resumed else self.walk[3820])
        post_count = int(self.walk[3820]) if resumed else 0
        first = int(s[996] if resumed else self.walk[3821]) - 1
        if first < 0 and post_count:
            first = handoff + int(self.walk[3821]) - 1
        # R01 explicitly allows the body to touch the ground during a sit.
        # Check ordinary walk windows separately, excluding the seated phase.
        stop = int(s[990]) - 1 if s[990] else len(y)
        if s[990] and drop and stop >= begin + 22:
            # s[990] counts calls. The injected skip consumes one physics tick.
            stop += 1
        pre_end = min(stop, prefix)
        post_end = stop if resumed else handoff
        windows = [seg for seg in (y[:pre_end], y[handoff:post_end]) if len(seg)]
        carry = max((float(seg[:, 94].max()) for seg in windows), default=0.0)
        drift = max((float(sliding(seg)) for seg in windows), default=0.0)
        flags = []
        if carry > .2:
            flags.append("walk_support")
        if drift > .05:
            flags.append("walk_slide")
        moves = np.abs(np.diff(y[:, 64:78], axis=0)).max(axis=1)
        walk_jump = max(moves[:max(0, pre_end - 1)].max(initial=0),
                        moves[handoff - 1:post_end - 1].max(initial=0))
        r.update(
            actor=actor, task=f"wait{wait}" + ("_prior" if prior else ""),
            success=r.pop("ok"), errors=r.pop("bad"), trajectory=r.pop("traj"),
            fall="fall" in r["hard"], refused="refusal" in r["hard"],
            surface=contact.profile(kind, seed).tolist(),
            drop_schedule=[begin + 22] if drop else [], ticks=len(y),
            trigger=pre_count + post_count, pre_trigger=pre_count,
            post_trigger=post_count, first_trigger=first,
            alpha_end=float(self.walk[3800]), resumed=resumed,
            pre_length=prefix, rise_start=begin, handoff=handoff,
            actual_refusal_tick=stop if s[990] else None,
            pre_return_hash=sha256(y[:handoff]).hexdigest(),
            walk_reason=int(s[994] if actor != "code" else s[2048 + 9]),
            walk_nonfoot_n=carry, walk_slip_mm=drift * 1000, walk_jump=float(walk_jump),
            audit_hard=flags,
        )
        return r, y

    def run(self, case, actor):
        if actor not in ("code", "candidate"):
            raise ValueError(actor)
        if actor == "candidate":
            self.dll.tune(self.params.ctypes.data)
        runner = self.seat_once if case[0] == "rise" else self.reverse_once
        r, y = runner(case, actor)
        if y.shape[1] != 96 or r["trajectory"] != sha256(y).hexdigest():
            raise RuntimeError("wrong 96-column trajectory")
        if "truncated" in r["errors"] and not r["hard"]:
            r["audit_hard"].append("unexplained_truncation")
        sim = self.seat.sim if case[0] == "rise" else self.back.sim
        r.update(
            panel=case[0], family=case[1] % 4, voltage=float(sim.c.voltage),
            drop_coeff=float(sim.c.drop), vel_lag=int(sim.c.vel_lag),
            total_mass=float(sim.m.body_mass.sum()), friction=list(sim.c.fr),
        )
        return r, y
