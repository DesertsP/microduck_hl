"""Candidates for risk activation, dynamic stop and tightly bounded compensation."""

import numpy as np

from . import direction, predict, unified
from .simulator import HERE


def source():
    # During braking only, use a second regulator identified on delayed
    # sensor histories. Gate by predicted tilt before large attitude excursions.
    code = predict.source()
    key = "    if(!move && x[1]<48. && p[36]!=0.)"
    assert code.count(key) == 1
    return code.replace(
        key,
        """
    if(!move && x[1]<=65. && p[42]>0. && x[9]<=0. && x[12]<=0.){
        double weight=p[43]+(1.-p[43])*risk;
        if(weight>0.){
            double alt[14],features[52];
            for(int i=0;i<48;i++)features[i]=v[i];
            features[5]+=1.;
            features[48]=features[49]=features[50]=0.;
            features[51]=1.;
            linear(p+(int)p[42],0,features,alt);
            for(int i=0;i<14;i++){
                if(i>=5 && i<=8 && p[45]<.5)continue;
                double dv=alt[i]-u[i];
                if(dv>p[44])dv=p[44];
                if(dv< -p[44])dv=-p[44];
                u[i]+=weight*dv;
            }
            x[16]+=1.;
        }
    }
"""
        + key,
    )


def build():
    return direction.library(source(), "correct").control


def extra(q, i, k):
    f = np.load(HERE.parent / "runs" / "rescue01" / f"res{i}_{k}.npz")
    a = f["idle"]
    assert np.array_equal(q[96:148], f["scales"])
    return np.r_[
        0.0, len(a), np.zeros(94), f["scales"], a[:, :52].ravel(), a[:, 52:].ravel()
    ]


def make(i, k, weight, edge=0.06, cap=0.14, neck=True, base=None, back="land03_76"):
    q = direction.params(i, brake=0) if base is None else base.copy()
    if k >= 0:
        q[28] = edge
        q[42:46] = len(q), weight, cap, float(neck)
        q = np.r_[q, extra(q, i, k)]
    return unified.combine(unified.starting(), q, unified.recovery(back))


def designs(group):
    ctrl = build()
    if group == "correct":
        out = {}
        for i in (8, 9, 10, 11):
            out[f"{i}base"] = (ctrl, make(i, -1, 0))
            for k in range(3):
                for t, w in enumerate([0.0, 0.36, 1.0]):
                    out[f"{i}_{k}_{t}"] = (ctrl, make(i, k, w))
        return out
    from .combined_tune import candidates

    return candidates(group)
