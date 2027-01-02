"""Explore the rate and actuator error envelope after the first margin pass.
No use of terrain truth or absolute clock. Require room for corrective motion
only when the pitch forecast and support index are both trustworthy.
"""
from . import margin,coverage,quick,legacy
import numpy as np,sys

def source():
    s=margin.source()
    i=s.index('static int update')
    j=s.index('API int adaptive')
    h=s[i:j]
    h=h.replace('rate2<=1.68*1.68','rate2<=1.76*1.76').replace('a[39]<=1.10','a[39]<=1.145')
    h=h.replace('a[30]-a[29]>=.006','a[30]-a[29]>=.002')
    old='''int budget=fabs(o[2])<=k[9] && fabs(o[0])<=k[3] &&
                   sq<k[10]*k[10] && -o[3]>k[11];'''
    new='''/* Roll-dominated and yaw-dominated angular motion require
           different contact margins. Limit total oblique motion also. */
        double yaw=fabs(o[2]), roll=fabs(o[0]);
        double forecast=-o[3]-.026*clip1(o[1],.8);
        int budget=yaw<=k[9] && roll<=k[3] && yaw*roll<2.65 &&
                   sq<k[10]*k[10] && -o[3]>k[11] && forecast>.041;'''
    assert h.count(old)==1 and 'a[30]-a[29]>=.002' in h
    return s[:i]+h.replace(old,new)+s[j:]

def grid():
    out={}
    rng=np.random.default_rng(180141)
    for i in range(60):
        choose=lambda seq:float(rng.choice(seq))
        th=choose([.102,.105,.106,.108,.109,.11,.11,.112,.114])
        support=choose([.68,.73,.76,.78,.81])
        rate=choose([1.07,1.15,1.20,1.27,1.31,1.40])
        yaw=choose([1.71,1.82,1.94,2.,2.10,2.20])
        err=choose([.84,.93,.98,1.03,1.13,1.2])
        minx=choose([.039,.042,.044,.047,.050,.053,.056])
        radius=choose([.111,.115,.117,.117,.12])
        out[f's{i:02d}']=[th,-support,-.68,rate,.75,radius,155,18,.25,yaw,err,minx]
    return out

def run(name,workers):
    src=source()
    cfg=grid()
    for label,bank in [('motors',['bank_motor']),('loads',['bank_pressure','bank_endurance']),
                       ('wide',['bank_novel']),('initial',None)]:
        if not cfg:break
        tag=name+'_'+label
        if bank:quick.run(tag,src,cfg,bank,workers)
        else:legacy.run(tag,src,cfg,workers)
        cfg={k:cfg[k] for k in coverage.summary(tag)}
        print('remaining',label,list(cfg),flush=True)
if __name__=='__main__':run(sys.argv[1],int(sys.argv[2]))
