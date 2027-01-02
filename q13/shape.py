"""Optional head alignment and full descent distillation, development only."""
from . import motion as M,forensics as F
from .arena import *
def composite():
    src=M.composite(F.augmented())
    assert 'int rc=early(' in src
    return src.replace('static int student(','static int staged(')+"""
static int student(const double*p,double*s,const double*o,double*u,int flags,int slot){
    int t=s[900]?(int)s[901]:-50;
    int rc=staged(p,s,o,u,flags,slot);
    if(rc || slot!=SITSTAND || t<=170 || t>=300 || params[68]<=0. || s[1750])return rc;
    double h=bound((t-170.)/25.,0.,1.)*bound((300.-t)/25.,0.,1.);
    double a=h*h*(3.-2.*h)*params[68];
    double e=clip1(-.08-u[6],.52);
    u[6]=o[40]+clip1(u[6]+a*e-o[40],.39);
    const double*q=p+(int)p[(int)p[5]];
    if(bounded_motion(q,o,u))return lockout(s,18);
    inside(s,u,q[5]);
    return APPLIED;
}
"""
def add(k,d=0.,u=0.,h=0.):
    assert len(k)==60
    return k+[d,u,0.,0.,.7,.75,1.,3.,h],TMP/'table02.npy'
def variants():
    v=M.P.knobs()['2_32'][0]+[0.]*5
    return {f'd{d}u{u}h{h}':add(v,d,u,h) for d,u,h in [
       (0,0,0),(.2,0,0),(.3,0,0),(.42,0,0),(.3,.04,0),(0,0,.5),(0,0,1),(.3,0,.5),(.3,0,1)]}
if __name__=='__main__':M.assess(sys.argv[1],design(12156000,40),variants(),int(sys.argv[2]),composite())
