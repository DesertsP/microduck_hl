"""A33 onward. Preserve command changes when transferring after an intervention."""
from .early import *

def fixed():
    # A27 and successors replay a versioned fixed forecaster on fresh groups.
    d=json.loads((OUT/"a27"/"design.json").read_text())
    return np.array(d["extra"]["beta"],float)

def pivot(beta,blob=None):
    s=program(beta,blob)
    s=s.replace('if(ret || s[0]!=NORMAL)return ret;', '''
    if(ret || s[0]!=NORMAL){
        for(int i=0;i<296;i++)if(i!=19 && i!=20 && i!=21)a[i]=0.;
        return ret;
    }''')
    s=s.replace('if(moving && !s[590]){','if(moving && !s[590] && fabs(o[50])<.32){')
    s=s.replace('desired[50]=sc*','desired[50]+=sc*').replace('desired[49]=sc*','desired[49]+=sc*')
    s=s.replace('if(!forward && !braking)a[28]=0.;','''
    /* Leave yaw and reversing requests to the original control path.
       Smoothly decay active feedback while respecting the per-step bound. */
    if((!forward && !braking) || (forward && fabs(o[50])>=.32))a[28]=0.;''')
    return s

def panel_versions():
    return {f'f{i:02}':[th,.062,blend,lim,slew,.18,400,10.,angle,.72,sc,.065]
            for i,(th,angle,lim,slew,sc,blend) in enumerate((
                (.29,.117,.14,.14,.55,1.),
                (.29,.106,.14,.14,.55,1.),
                (.41,.117,.14,.14,.55,1.),
                (.41,.106,.14,.14,.55,1.),
                (.35,.113,.14,.08,.55,1.),
                (.35,.113,.14,.14,.55,1.),
                (.35,.113,.18,.12,.55,1.),
                (.35,.113,.14,.14,.85,1.),
                (.35,.113,.14,.14,.55,.85),
                (.35,.113,.12,.11,.55,1.),
            ))}

def run_pivot(name,ref,v,beta,s):
    go(name,ref,v,beta,s)

if __name__=="__main__":
    name,ref=sys.argv[1:3]
    b=fixed()
    run_pivot(name,ref,panel_versions(),b,pivot(b))

