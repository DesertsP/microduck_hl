"""Combine immutable gait, steering and get-up blocks into a single pure C controller."""

import numpy as np

from . import balance_rise, direction, guarded, prime, rounds
from .simulator import HERE


def source():
    a = prime.source().replace("API int control(", "static int straight(")
    b = direction.source().replace("API int control(", "static int steer(")
    for key in ["linear.h", "hold.h"]:
        b = b.replace(f'#include "{key}"', "")
    c = balance_rise.source().split("__declspec")[0]
    code = "\n".join(
        [
            a,
            b,
            c,
            *[(HERE / f).read_text() for f in ["roll.h", "guardian.h", "unified.c"]],
        ]
    )
    return code.replace(
        "#define API __declspec(dllexport)",
        "#if defined(_WIN32) || defined(__TINYC__)\n#define API __declspec(dllexport)\n#else\n#define API\n#endif",
    )


def build():
    return direction.library(source(), "unified").control


def starting(model="sen6", warmup=28, beta=0.45):
    p = rounds.second(model=model, cap=0.39, start=0.245, b=beta)
    p[2] = warmup
    return p


def recovery(back="back02_84", front="rollfront01_75", left="rollside01_75"):
    prefix = guarded.constants(front, left, "back02_84")
    if back.startswith("land"):
        b = balance_rise.load(back)
        b[0] = 0.0
        return np.concatenate((prefix[:152], b))
    return np.r_[guarded.constants(front, left, back), np.zeros(120)]


def combine(straight, multi, rise, return_to_forward=False):
    return np.r_[
        400.0,
        400.0 + len(straight),
        float(return_to_forward),
        np.zeros(5),
        rise,
        straight,
        multi,
    ]


def test_library():
    return direction.library(
        source()
        + """
/* Only for experiments. Separate read-only interlock schedule after gains.
   A no-write status holds the last issued target in the simulated adapter. */
API int simulate_guard(const double*p,double*s,const double*o,double*u){
    int t=(int)s[1000]++;
    if(t>=500)return 1;
    int status=duck_step(p,s,o,u,(int)p[(int)p[3]+t]);
    if(status)for(int i=0;i<14;i++)u[i]=o[34+i];
    s[2048+t]=s[0];s[2560+t]=status;
    return 0;
}""",
        "fulltest",
    )


def episode(
    sim, fn, p, seed, side, world="nominal", settled=True, flags=None, modify=None
):
    x, h = sim.pose(seed, side, 500, world, settled=settled)
    if modify:
        modify(x)
    if flags is None:
        flags = np.full(500, 127.0)
    assert len(flags) == 500
    packet = np.r_[p, flags]
    packet[3] = len(p)
    y = sim.run(fn, x, packet)
    state = sim.state.copy()
    state[512:1536] = state[2048:3072]
    r = guarded.assess(y, h, state)
    r["confirmed"] = r["success"] and r["phase"] == 6
    return r
