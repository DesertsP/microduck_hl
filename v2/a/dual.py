"""Dual braking response after forward motion, no movement overrides."""
from .entry import *
from .rebound import cue_rebound
from . import balanced

def load_fit():
    def coef(n):
        return json.loads((policy.DIR/(n+"_coeff.json")).read_text())["coefficients"][1]
    return np.array([coef("a47"),coef("a48")])

def generate(beta,blob):
    adapter=(policy.DIR/"braking.c").read_text(encoding='utf-8-sig')
    lookup=(policy.DIR/"surface.c").read_text(encoding='utf-8-sig')
    code=adapter.replace("    /* LOOKUP */",lookup)
    return "\n".join(((PKG/"controller.c").read_text(encoding="utf8"),
        balanced.coefficients(blob),cue_rebound(),vector("reverseA",beta[0]),
        vector("crestA",beta[1]),code))

def versions():
    return {f'b{i:02}':[.35,.41,tilt,.18,hi,roll,low,1.90,.067,.72,yaw,.145]
           for i,(tilt,hi,roll,low,yaw) in enumerate((
             (.126,2.05,.060,.90,.32),(.126,2.05,.060,.90,1.86),
             (.119,1.85,.055,1.,.32),(.119,1.85,.055,1.,1.86),
             (.11,1.8,.05,1.10,.32),(.11,1.8,.05,1.10,1.86)))}

def selected():
    import v2.a.rebound as rb
    from .reversal import settings,first_only
    from .brakelock import versions as basic
    x=load_fit()
    b=fixed();b[1]=x[0]
    cases=rb.selected(REFS,b,basic())
    b[1]=x[1]
    cases.update(first_only(REFS,b,settings()))
    return cases

if __name__=="__main__":
    b=load_fit()
    s=generate(b,gate_data())
    routine(sys.argv[1],REFS,versions(),b,s,cases=selected())

