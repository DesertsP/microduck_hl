"""A66. Two admission windows following forward stops.
The direct counter-swing cue uses A59 m00 only on a straight command.
The less specific crest proxy retains the A63 c01/c02/c03 restrictions.
"""
from . import fused
from .fused import REFS, load_fit, gate_data, routine, data, sys

def controller(beta,blob):
    s=fused.controller(beta,blob)
    fragment="if(moderate && tr[6]<=k[2] && o[3]>-k[8])accepted=1;"
    branch="""/* The direct cue is more specific. During a low-yaw stop it
                    uses the same response window as A59 m00. */
                int straight=tr[7]<=.32;
                if(straight){
                    if(cross<=2.1 && roll<=.055 && -omega>=.55 && -omega<=2.05 &&
                       tr[6]<=.11 && clock<=30.)accepted=1;
                }else if(moderate && tr[6]<=k[2] && o[3]>-k[8])accepted=1;"""
    assert s.count(fragment)==1
    s=s.replace(fragment,branch).replace("clock<=k[7] && tr[7]<=k[10]", 
            "clock<=30. && tr[7]<=k[10]")
    s=s.replace("int moderate=(cross<=k[1]", "int moderate=(clock<=k[7] && cross<=k[1]")
    return s

def variants():
    return {"d"+n[1:]:k for n,k in fused.variants().items() if n not in ("c00","c04")}

def onset(z,k):
    t=fused.eligible(z,k)
    if z[1] is not None:
        when=fused.eligible([z[0],z[1],None],fused.variants()["c00"])
        if when>=0 and (t<0 or when<t):t=when
    return t

if __name__=="__main__":
    b=load_fit()
    refs=REFS+("x08","x09")
    obs=fused.claims(refs,b,fused.variants())
    choices=variants()
    name=sys.argv[1]
    routine(name,refs,choices,b,controller(b,gate_data()),cases={k:z[0] for k,z in obs.items()})
    z=data(name)
    for n,k in choices.items():
        for case,y in z[n].items():
            expected=onset(obs[case],k)
            assert expected==y["first_trigger"],(n,case,expected,y["first_trigger"])

