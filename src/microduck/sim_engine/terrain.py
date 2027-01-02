"""Sole compliance and wood/mat ground contact models for the C rollout engine."""

from __future__ import annotations

from typing import Any

import numpy as np

from ..paths import ENGINE_CSRC_ROOT

KINDS: tuple[str, ...] = ("wood", "mat", "enter", "exit", "split", "patch")

_LAB_HOOK = """
static const double *surface, *events, *mount;
static double *logbuf;
API void set_lab(const double*t,const double*f,const double*z,double*l){
    surface=t; events=f; mount=z; logbuf=l;
}
"""

_CONTACT_C = r"""
static double terrain_ramp(double x) {
    if(x<=0.) return 0.;
    if(x>=1.) return 1.;
    return x*x*(3.-2.*x);
}

static double exposure(mjModel*m,mjData*d,Config*c,const double *terrain,int i){
    int kind=(int)terrain[0], a=(int)terrain[1], g=(int)c->feet[i];
    if(kind==0) return 0.;
    if(kind==1 || kind==5) return 1.;
    double *r=d->geom_xmat+9*g+3*a, *sz=m->geom_size+3*g;
    double hw=fabs(r[0])*sz[0]+fabs(r[1])*sz[1]+fabs(r[2])*sz[2];
    double z=(d->geom_xpos[3*g+a]-terrain[2])/(hw>1.e-6?2.*hw:1.e-6);
    double w=terrain_ramp(.5+z);
    return kind==3 ? 1.-w : w;
}

static void contact_patch(mjModel*m,mjData*d,Config*c,const double *terrain,int i){
    int g=(int)c->feet[i],j;
    double *pt=d->geom_xpos+g*3, *fr=m->geom_friction+g*3;
    double *sr=m->geom_solref+g*2, *imp=m->geom_solimp+g*5;
    int zone=pt[0]<3.?0:(pt[0]<7.?1:2);
    double w=exposure(m,d,c,terrain,i);
    fr[0]=c->ground[zone*2+i]; fr[1]=.005; fr[2]=.0001;
    sr[0]=c->compliance[zone]; sr[1]=1.;
    imp[0]=.9; imp[1]=.95; imp[2]=.001; imp[3]=.5; imp[4]=2.;
    m->geom_condim[g]=3;
    if(w<=0.)return;
    double v=0.;
    if(terrain[9]>0.)v=terrain[9]*sin(47.*pt[0]+terrain[10])*cos(53.*pt[1]-.5*terrain[10]);
    double h=terrain[6]*(1.+.5*v);
    double tc=terrain[3]*(1.+v);
    double lo=terrain[5]-.12*v;
    double bottom=0.;
    if(terrain[11]>0.) {
        double depth=0.;
        for(j=0;j<d->ncon;j++){
            mjContact *ct=d->contact+j;
            if(((ct->geom[0]==0 && ct->geom[1]==g)||(ct->geom[1]==0 && ct->geom[0]==g))
                 && -ct->dist>depth) depth=-ct->dist;
        }
        bottom=terrain_ramp((depth/h-.68)/.27);
    }
    tc+=bottom*(.014-tc);
    double damp=terrain[4]+bottom*(1.-terrain[4]);
    sr[0]+=w*(tc-sr[0]); sr[1]+=w*(damp-1.);
    imp[0]+=w*(lo-.9); imp[1]+=w*(.999-.95);
    imp[2]+=w*(h-.001); imp[3]+=.1*w;
    fr[0]*=1.+w*(terrain[7]-1.);
    if(terrain[8]>0.){
        m->geom_condim[g]=4;
        fr[1]=w*terrain[8];
    }
}
"""

_PATCH_LOOP = """
    for(i=0;i<2;i++){
      logbuf[t*4+i]=exposure(m,d,c,surface,i);
      contact_patch(m,d,c,surface,i);
    }
"""


def contact_profile(
    kind: str = "wood",
    seed: int = 0,
    edge: float | None = None,
    axis: str = "x",
    strength: float = 1.0,
    *,
    tc: float | None = None,
    damping: float | None = None,
    dmin: float | None = None,
    thickness: float | None = None,
    mu: float = 1.0,
    torsion: float = 0.0,
    rough: float | None = None,
    phase: float | None = None,
    backing: bool = True,
) -> np.ndarray:
    """Pack a 12-float sole-contact compliance profile (wood, mat, transitions)."""
    if kind not in KINDS or axis not in ("x", "y") or not 0.25 <= strength <= 1.65:
        raise ValueError("Invalid surface kind, axis, or strength")
    if kind == "split":
        axis = "y"
    if edge is None:
        edge = 0.0 if kind == "split" else 0.20
    r = np.random.default_rng([int(seed), 19837]).uniform(-1, 1, 5) if seed else np.zeros(5)
    tc_v = 0.020 + 0.016 * strength * (1 + 0.27 * r[0]) if tc is None else tc
    damp_v = 1.0 + 0.10 * r[1] if damping is None else damping
    dmin_v = 0.90 - strength * (0.14 + 0.04 * r[2]) if dmin is None else dmin
    thick_v = 0.012 + 0.003 * r[3] if thickness is None else thickness
    phase_v = np.pi * r[4] if phase is None else phase
    rough_v = (0.25 if kind == "patch" else 0.0) if rough is None else rough
    p = np.asarray(
        [
            KINDS.index(kind),
            int(axis == "y"),
            edge,
            tc_v,
            damp_v,
            dmin_v,
            thick_v,
            mu,
            torsion,
            rough_v,
            phase_v,
            int(backing),
        ],
        dtype=np.float64,
    )
    if not (
        np.isfinite(p).all()
        and 0.012 <= tc_v <= 0.08
        and 0.6 <= damp_v <= 1.6
        and 0.40 <= dmin_v <= 0.95
        and 0.004 <= thick_v <= 0.030
        and 0.5 <= mu <= 1.6
        and 0.0 <= torsion <= 0.03
        and 0.0 <= rough_v <= 0.40
    ):
        raise ValueError("Contact profile outside supported range")
    return p


def restore_feet(sim: Any) -> None:
    """Restore nominal foot contact parameters before episode reset."""
    m, feet = sim.m, sim.w.feet
    m.geom_solimp[feet] = [0.9, 0.95, 0.001, 0.5, 2.0]
    m.geom_solref[feet] = [0.02, 1.0]
    m.geom_condim[feet] = 3
    m.geom_friction[feet] = [1.0, 0.005, 0.0001]


def terrain_engine_source() -> str:
    """Compose the terrain-instrumented C rollout engine from frozen ``csrc/engine/engine.c``."""
    code = (ENGINE_CSRC_ROOT / "engine.c").read_text(encoding="utf-8")

    def replace_once(old: str, new: str) -> None:
        nonlocal code
        if code.count(old) != 1:
            raise ValueError(f"Expected unique engine anchor: {old[:40]!r}")
        code = code.replace(old, new)

    start = code.index("    for(i=0;i<2;i++){\n      int g=(int)c->feet[i];\n      double x=")
    replace_once(code[start : code.index("    double limit=", start)], _PATCH_LOOP)
    replace_once("API int inspect(", _LAB_HOOK + _CONTACT_C + "\nAPI int inspect(")
    replace_once("-c->home[i]+c->bias[i]", "-c->home[i]-mount[i]+c->bias[i]")
    replace_once("double u=c->home[i]+c->scale*raw;", "double u=c->home[i]+c->scale*raw+mount[i];")
    replace_once(
        "    if(act(par,state",
        "    if(t && events[t]){\n      memcpy(o+50,o-96+50,42*sizeof(double));\n    }else{\n    if(act(par,state",
    )
    replace_once(
        "    memcpy(d->xfrc_applied",
        "    }\n    logbuf[t*4+3]=state[3800];\n    memcpy(d->xfrc_applied",
    )
    replace_once(
        "      step(m,d);",
        "      for(j=0;j<14;j++)logbuf[t*4+2]+=d->ctrl[j]*d->ctrl[j]/c->ticks;\n      step(m,d);",
    )
    return code
