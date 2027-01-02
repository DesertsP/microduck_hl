"""Separate trigger, first physical response, slip crossing and exposure windows."""
from itertools import chain

import numpy as np

from experiment01.score import angles, sliding
from v2.scan import sliced
from .replay import cached, read
from .source import ROOT, features, new, require, stop, tag


def paths(y):
    # Keep exactly the same arithmetic and threshold as experiment01.score.sliding.
    loaded = y[:, 7:9] > .2
    accum = np.cumsum(y[:, 11:13] * loaded, axis=0)
    accum -= np.maximum.accumulate(np.where(loaded, 0., accum), axis=0)
    return accum


def first(mask):
    indices = np.flatnonzero(mask)
    return int(indices[0]) if len(indices) else None


def phase(y, t):
    a, b = y[t, 7:9] > .2
    return "both" if a and b else "L" if a else "R" if b else "air"


def sensor(y, i):
    return features(np.r_[y[i, 16:50], y[i-1, 50:64]])


def one(a, b, group, batch, x):
    if batch == "gate13":
        old = cached(a)
    else:
        old = ROOT / "runs/terrain" / a["batch"] / "traces" / (tag(a) + "-code.npz")
    q, _ = read(old, a)
    y, aux = read(cached(b), b)
    f = b["first_trigger"]
    require(a["drops"] == b["drops"] == 0 and f == first(aux[:, 3] > 0), "unexpected lost/held call")
    require(np.array_equal(y[:f], q[:f]), "prefix")
    require(np.array_equal(y[f, 16:50], q[f, 16:50]), "exposed controller observation")
    if batch != "gate13":
        view = sliced(a, x)
        require(np.array_equal(view[:f+1, :34], q[:f+1, 16:50]) and
                np.array_equal(view[1:f+1, 34:48], q[:f, 50:64]), "scan prefix")
    p, old_p = paths(y), paths(q)
    for data, s, row in ((q, old_p, a), (y, p, b)):
        require(sliding(data) == s.max() and abs(row["slip_mm"] - s.max()*1000) < 1e-9, "score mismatch")
        require(("slide" in row["hard"]) == (s.max() > .05), "label")
    over = first((p > .05).any(1))
    hit = over if over is not None else int(p[f:].max(axis=1).argmax()) + f
    leg = int(p[hit].argmax())
    left = np.flatnonzero(y[:hit+1, 7+leg] <= .2)
    start = int(left[-1] + 1) if len(left) else 0
    require(start <= hit, "empty interval")
    n = min(len(q), len(y))
    raw = first((q[:n, 50:64] != y[:n, 50:64]).any(1))
    phy = first((q[:n, :15] != y[:n, :15]).any(1))
    require(raw is not None and raw >= f and phy is not None and phy >= raw, "order")
    stop_frame = stop(b)
    if stop_frame is None:
        stop_frame = first(y[:, 95] >= 0)
    window = slice(start, hit+1)
    load = y[window, 7+leg]
    delta = y[window, 11+leg] * 1000
    high = start + int(delta.argmax())
    tilt, _ = angles(y)
    old_tilt, _ = angles(q)
    common = min(hit+1, len(q))
    end = min(len(q), len(y)) - 1
    slip_here = p[hit, leg] * 1000
    prior = p[f-1, leg] * 1000 if start < f else 0.
    inherited = p[phy-1, leg] * 1000 if start < phy else 0.
    fresh = delta[max(0, len(q)-start):].sum()
    require(abs(delta.sum() - slip_here) < 1e-8, "increment decomposition")
    entry = dict(
        batch=batch, actor=b["actor"], case=tag(a), group=group, seed=a["seed"], kind=a["kind"],
        task=a["task"], lag_ms=a["lag"], imu_ms=a["imu"], stop=stop_frame,
        first=f, decision_phase="stop" if stop_frame is not None and f >= stop_frame else "drive",
        raw=raw, response=phy, load_start=start, foot="LR"[leg],
        first50=over, focus=hit, delay=hit-f, duration=hit-start+1,
        after_stop=stop_frame is not None and hit >= stop_frame,
        after_q09=hit >= len(q), starts_after_q09=start >= len(q),
        act_at_focus=aux[hit, 3], active_until=int(np.flatnonzero(aux[:, 3] > 0)[-1]),
        base_ticks=len(q), ticks=len(y), base_fall=a["fall"], fall=b["fall"],
        base_pass=a["success"], passed=b["success"], refused=b["refused"],
        base_hard=" ".join(a["hard"]), hard=" ".join(b["hard"]), errors=" ".join(b["errors"]),
        base_first10=a["first10"], first10=b["first10"], new_slide=new(a, b),
        prior_phase=phase(q, f-1), at_response=phase(y, phy), at_cross=phase(y, hit),
        base_N_prior=q[f-1, 7+leg], N_at_cross=load[-1], N_mean=load.mean(),
        share_both=(y[window, 8-leg] > .2).mean(), weak_mm=delta[load <= 1.].sum(),
        both_mm=delta[y[window, 8-leg] > .2].sum(),
        first_load_mm=delta[0], max_step_mm=delta.max(), max_step_frame=high, max_step_N=load[high-start],
        first_load_N=load[0], N_other_at_cross=y[hit, 8-leg],
        prev_clear=start > 0 and y[start-1, 9+leg] == 0,
        prev_N=y[start-1, 7+leg] if start > 0 else None,
        last_frame_before_fall=bool(b["fall"] and hit == len(y)-1),
        to_end=len(y)-1-hit,
        post_change_segment=start >= phy, to_landing=start-f, landing_to_cross=hit-start,
        after_zero_start=stop_frame is not None and start >= stop_frame,
        peak_start_mm=1000*p[start, leg],
        sole_x_net_mm=1000 * (y[hit, 13+leg] - y[max(0, start-1), 13+leg]),
        base_peak_mm=a["slip_mm"], peak_mm=b["slip_mm"], focus_mm=slip_here, pre_trigger_mm=prior,
        pre_response_mm=inherited, after_response_mm=slip_here-inherited, after_q09_mm=fresh,
        before_common_cutoff_mm=p[:common].max()*1000, common_base_peak_mm=old_p[:n].max()*1000,
        common_peak_mm=p[:n].max()*1000, base_at_common_mm=old_p[end, leg]*1000,
        at_common_mm=p[end, leg]*1000, base_at_focus_mm=old_p[hit, leg]*1000 if hit < len(q) else None,
        before_tilt=tilt[f-1], tilt_at_focus=tilt[hit], tilt_at_peak_step=tilt[high],
        raw_delta0=abs(y[raw, 50:64] - q[raw, 50:64]).max(),
        base_trajectory=a["trajectory"], trajectory=b["trajectory"],
        **sensor(y, f),
    )
    for m in (20, 30, 40):
        r = first(p[window, leg] * 1000 >= m)
        entry[f"f{m}"] = r + start if r is not None else None
    # Trigger- and threshold-centred diagnostic rows. No post-trigger value feeds pre().
    frames = []
    centers = (f, phy, start, high, hit, end, stop_frame, b["first10"])
    ticks = sorted(set(chain.from_iterable(range(t-3, t+4) for t in centers if t is not None)))
    for t in ticks:
        if not 1 <= t < len(y):
            continue
        row = dict(case=tag(a), actor=b["actor"], t=t, since_trigger=t-f, since_focus=t-hit,
                   alpha=aux[t, 3], vx=y[t, 94], tilt=tilt[t],
                   base_tilt=old_tilt[t] if t < len(q) else None,
                   raw_delta=abs(y[t, 50:64]-q[t, 50:64]).max() if t < len(q) else None)
        for j, side in enumerate("LR"):
            for field, index, factor in (("load_N", 7, 1), ("step_mm", 11, 1000), ("sole_x_m", 13, 1)):
                row[side+"_"+field] = y[t, index+j] * factor
                row["base_"+side+"_"+field] = q[t, index+j] * factor if t < len(q) else None
            row[side+"_mm"] = p[t, j] * 1000
            row["base_"+side+"_mm"] = old_p[t, j] * 1000 if t < len(q) else None
        row.update(sensor(y, t))
        frames.append(row)
    return entry, frames
