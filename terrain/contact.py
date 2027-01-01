"""Exploratory MuJoCo sole contact. No terrain inputs are available to the policy."""
import numpy as np


KINDS = ("wood", "mat", "enter", "exit", "split", "patch")
FIELDS = ("kind", "axis", "edge", "tc", "damping", "dmin", "thickness",
          "mu", "torsion", "rough", "phase", "backing")


def profile(kind="wood", seed=0, edge=None, axis="x", strength=1., *, tc=None,
            damping=None, dmin=None, thickness=None, mu=1., torsion=0.,
            rough=None, phase=None, backing=True):
    """Pack one surface. Units m, s, rad. Seed zero selects central values.

    enter/exit refer to increasing world coordinates. split is enter along y,
    centred at zero. Use exit with axis='y', edge=0 for the mirrored split.
    """
    if kind not in KINDS or axis not in ("x", "y") or not .25 <= strength <= 1.65:
        raise ValueError("invalid surface, axis or strength")
    if kind == "split":
        axis = "y"
    if edge is None:
        edge = 0. if kind == "split" else .20
    r = (np.random.default_rng([int(seed), 19837]).uniform(-1, 1, 5)
         if seed else np.zeros(5))
    if tc is None:
        tc = .020 + .016 * strength * (1 + .27 * r[0])
    if damping is None:
        damping = 1. + .10 * r[1]
    if dmin is None:
        dmin = .90 - strength * (.14 + .04 * r[2])
    if thickness is None:
        thickness = .012 + .003 * r[3]
    if phase is None:
        phase = np.pi * r[4]
    if rough is None:
        rough = .25 if kind == "patch" else 0.
    p = np.asarray([KINDS.index(kind), int(axis == "y"), edge, tc, damping,
                    dmin, thickness, mu, torsion, rough, phase, int(backing)], dtype=np.float64)
    if not (np.isfinite(p).all() and .012 <= tc <= .08 and .6 <= damping <= 1.6
            and .40 <= dmin <= .95 and .004 <= thickness <= .030
            and .5 <= mu <= 1.6 and 0. <= torsion <= .03 and 0. <= rough <= .40):
        raise ValueError("outside the exploratory profile range")
    return p


def restore(sim):
    """Undo per-sole model changes before reset, including the initial mj_forward."""
    m, feet = sim.m, sim.w.feet
    m.geom_solimp[feet] = [.9, .95, .001, .5, 2.]
    m.geom_solref[feet] = [.02, 1.]
    m.geom_condim[feet] = 3
    m.geom_friction[feet] = [1., .005, .0001]


def source():
    """Insert after Config in an isolated copy of the roll-out engine."""
    return r"""
static double terrain_ramp(double x) {
    if(x<=0.) return 0.;
    if(x>=1.) return 1.;
    return x*x*(3.-2.*x);
}

static double exposure(mjModel*m,mjData*d,Config*c,const double *terrain,int i){
    int kind=(int)terrain[0], a=(int)terrain[1], g=(int)c->feet[i];
    if(kind==0) return 0.;
    if(kind==1 || kind==5) return 1.;
    /* Project the oriented sole bounds onto the boundary normal.
       This is a blended foot-level transition, not a per-vertex contact law. */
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
        /* Last solved contact only. Backing stiffens near the depth limit.
           A transient overshoot is possible, never clip height or velocity. */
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
