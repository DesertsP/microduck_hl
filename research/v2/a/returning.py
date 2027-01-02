"""A40. End a response only on consecutive measured, low-energy states.
Interventions can re-arm if a new high-confidence drive excursion develops.
"""
from .entry import *

def handback(beta,blob=None):
    s=entry(beta,blob)
    s=s.replace('if(danger==1 && !a[20])','if(danger==1 && a[28]<=0.)')
    s=s.replace('if(a[28]<=0.)a[245]=danger;','if(a[28]<=0.){a[245]=danger;a[247]=0.;a[248]=0.;}')
    s=s.replace('if(a[28]>0.){a[0]=1.;a[28]-=1.;}', '''
    if(a[28]>0. && a[245]==1.){
        a[247]+=1.;
        double predicted=o[3]+clip1(.035*omega,.14);
        double norm=predicted*predicted+o[4]*o[4];
        int settled=!danger && norm<.0049 && fabs(omega)<.95 && fabs(o[2])<1.95;
        if(a[247]>=k[2] && settled && (moving || (braking && clock>15.)))a[248]+=1.;
        else a[248]=0.;
        if(a[248]>=k[4]){a[28]=0.;a[248]=0.;}
    }
    if(a[28]>0.){a[0]=1.;a[28]-=1.;}''')
    s=s.replace('double adjust=k[2]*rate+k[4]*spread;', 'double adjust=0.*rate+0.*spread;')
    return s

def variants():
    return {f'q{i:02}':[.29,.062,window,.18,frames,9.,9.,10.,.117,.72,sc,.060]
            for i,(window,frames,sc) in enumerate(itertools.product(
                (8.,16.,25.,40.,65.,400.), (1.,3.),(.55,.8)))}

if __name__=="__main__":
    beta=fixed()
    selected=challenge()
    routine(sys.argv[1],REFS,variants(),beta,handback(beta),cases=selected)

