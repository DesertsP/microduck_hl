"""Respond to a deceleration only after sustained driving. No scripted trigger
time. Let delayed gravity through a bounded phase-recovery law; compare
continuous foot compensation to a small forward or back recovery step.
"""
from . import elastic,quick,bridge as b
import sys

def source():
    src=elastic.source()
    i=src.index("static int update")
    j=src.index("API int adaptive",i)
    z=src.index("    double speed=",j)
    e=src.index("    stance_b",z)
    return src[:i]+"""
static int update(double*a,const double*o,double pred){
    const double*k=g_bridge;
    int moving=o[48]>.055;
    int idle=fabs(o[48])<.02&&fabs(o[49])<.02&&fabs(o[50])<.06;
    if(moving){
        a[32]=bound(a[32]+1.,0.,75.);
        a[33]=0.;
    }else if(idle)a[33]+=1.;
    if((!moving && !idle)||a[33]>80.)a[32]=0.;
    int window=idle && a[32]>15. && a[33]>=k[10] && a[33]<=k[11];
    double radius=o[3]*o[3]+o[4]*o[4];
    double risk=.70*a[30]+.30*a[31];
    a[25]+=.62*(risk-a[25]);
    a[26]+=.3*(o[3]+clip1(.05*(o[2]*o[4]-o[1]*o[5]),.2)-a[26]);
    if(radius>.023)a[35]=18.;
    else if(a[35]>0.)a[35]-=1.;
    if(!a[20] && window && !a[35] && a[25]>=k[0] && o[3]<-.023
             && a[39]>=k[1] && radius<k[5]*k[5] && fabs(o[1])<=k[9]){
        a[22]=k[6]+k[7];
    }
    if(!idle && a[22]>k[7])a[22]=k[7];
    a[0]=bound(a[22]/k[7],0.,1.);
    if(a[22]>0.)a[22]-=1.;
    return a[0]>0.;
}

"""+src[j:z]+"""
    if(!o[48] && k[2]!=0.){
        double weight=bound((k[3]-a[20]+1.)*.25,0.,1.);
        v[48]=k[2]*weight;
    }
"""+src[e:]

def grid():
    out={}
    for i,(th,evidence,radius,angular,start,stop) in enumerate([
        (.12,.43,.112,1.20,1,50),(.095,.55,.106,1.,1,50),(.102,.43,.12,.92,1,21),
        (.126,.62,.10,1.10,4,38),(.103,.73,.11,1.20,1,50),(.095,.75,.09,.85,1,50)
    ]):
        for j,(g,lim,step,dur) in enumerate([
            (.76,.24,0.,0.),(.90,.32,0.,0.),(.75,.24,.095,11.),
            (.75,.24,-.09,10.),(.88,.39,.11,15.),(.86,.32,-.13,12.)
        ]):
            out[f'b{i}{j}']=[th,evidence,step,dur,g,radius,104,15,lim,angular,start,stop]
    return out

if __name__=="__main__":
    bname,workers=sys.argv[1:3]
    quick.run(bname,source(),grid(),sys.argv[3:],int(workers))
