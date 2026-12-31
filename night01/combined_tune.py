"""Integration and ablation of first-step, pitch projection and braking terms."""

from . import direction, rescue_tune, seven, twist_finalists, unified


def candidate(
    i,
    mode,
    g=0.0,
    q=0.0,
    memory=1.0,
    guard=0.06,
    neck=True,
    step=0,
    cap=0.14,
    scale=1.0,
    entry=False,
    model=1,
):
    a = (
        direction.params(i, brake=0)
        if mode < 0
        else next(
            p for key, p in twist_finalists.variants("combined") if key == f"{i}-{mode}"
        )
    )
    a[26:36] = g, q, guard, scale, 0.44 if entry else 0.0, 0.0, 0.0, 0.0, step, 0.095
    return rescue_tune.make(i, model, memory, guard, cap, neck, a, back="land03_85")


def candidates(group):
    if group != "integrate":
        from .validation import entrants

        return entrants(group)
    f = rescue_tune.build()
    out = {"previous": (unified.build(), seven.baseline())}
    for i in [8, 11]:
        for j, (mode, g, q, w, neck, extra, entry) in enumerate(
            [
                (-1, 0.0, 0.0, 1.0, True, 0, False),
                (-1, 0.0, 0.0, 0.0, True, 0, False),
                (-1, 0.008, 0.003, 1.0, True, 0, False),
                (-1, 0.012, 0.0, 1.0, True, 0, False),
                (-1, 0.008, 0.003, 0.18, True, 0, False),
                (7, 0.0, 0.0, 1.0, True, 0, False),
                (7, 0.008, 0.003, 1.0, True, 0, False),
                (7, 0.008, 0.003, 1.0, False, 0, False),
                (7, 0.008, 0.003, 1.0, True, 5, False),
                (7, 0.008, 0.003, 1.0, True, 0, True),
                (7, 0.012, 0.0, 1.0, True, 0, False),
                (5, 0.006, 0.002, 0.65, True, 0, False),
            ]
        ):
            out[f"{i}-{j}"] = (
                f,
                candidate(i, mode, g, q, w, neck=neck, step=extra, entry=entry),
            )
    return out
