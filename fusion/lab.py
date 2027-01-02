"""Single joint vector, isolated C state for each historical ABI."""
from .build import *
from brake import compat as b
import sys
from concurrent.futures import ProcessPoolExecutor
import time
from unittest.mock import patch
def seat_body():
    body=(seat/'extension.c').read_text()
    return ((out/'seat.inc').read_text() if (out/'seat.inc').exists() else 'static const double offsets[11][21][14]={0};\n')+'#define F (br+52)\n'+(root/'shared.c').read_text()+'\n'+body.replace('if(bounded_motion(q,o,u))', '''
        pressure(o,u,phase*F[28]);
        if(t>=60 && F[47]){
            double d=F[47]*clip1(o[3]+.07*o[1],.24);
            for(int i=0;i<=9;i+=9){
                double a=i?-d:d;
                u[i+2]+=a;u[i+3]+=1.3*a;u[i+4]+=.7*a;
            }
        }
        if(t>=30 && t<195 && F[30]!=0.){
            int block=(t-30)/15;
            double trust=F[30]*bound((t-30)/12.,0.,1.)*bound((195-t)/12.,0.,1.);
            for(int i=0;i<14;i++){
                double z=offsets[block][0][i];
                for(int j=0;j<20;j++)z+=o[j]*offsets[block][j+1][i];
                u[i]+=trust*clip1(z,.16);
            }
        }
        if(bounded_motion(q,o,u))''')
def init():
    setup()
    b.H.setup(body=seat_body())
    j.lab.dll.candidate.argtypes=[ct.c_void_p]*4
def chair(job,k,who='new',capture=False):
    b.D.P.push=(150+job[1]+job[7],job[8]) if len(job)>7 else None
    if who=='new':
        v=params.copy()
        for i in [4,5,6,7,36,37,38]:v[i]*=1.+k[29]
        k=extend(k)
        if k[41] or k[42]:v[12]=0.;v[25]=1.
        b.H.params({'fusion':v+k})
        setp(k)
    def execute():
        if who!='new':return b.H.execute(job[:7],who)
        with patch.object(b.H.lib,'candidate',j.lab.dll.candidate):
            return b.H.execute(job[:7],'fusion')
    if not capture:return execute()
    traces=[]
    def rec(fn):
        def run(*a):
            y=fn(*a);traces.append(y.copy());return y
        return run
    with patch.object(b.A,'raw',rec(b.A.raw)),patch.object(b.A,'session',rec(b.A.session)):
        r=execute()
    return r,traces[-1]
def motion(job,k,actor='test'):
    setp(k)
    r,y,z,l,q,s=j.trial(job,actor,True)
    f,u,re=r['fall'],r['stable'],r['relapse']
    g=np.linalg.norm(y[:,16:18],axis=1)
    r.update(delta=float(np.mean(np.diff(y[:,50:64],axis=0)**2)),
        clip=int(((y[:,15].astype(int)&1)!=0).sum()),
        slip=float((y[:,11:13]*(y[:,7:9]>.2)).sum()),
        idle=float(((z[:,:,10].mean(1)<.5)&(g<.7)).sum()*.02),
        rms=float(np.sqrt(np.mean(g**2))))
    return r
def probe(item):
    job,ks=item
    if isinstance(job[0],tuple):
        return [motion(job,k) for k in ks]
    return [chair(job,k) for k in ks]
def cohort(seed,n):
    a=[t for t in j.schedule(seed) if t[-1]=='live' and t[0][-1]==1.2]
    rng=np.random.default_rng(seed)
    rng.shuffle(a)
    return a[:n]+list(b.C.disturbances(seed+2000,max(1,n//24)))
def summary(rr):
    m=[v for v in rr if 'stable' in v]
    f=[v for v in m if v['fall']>=0]
    u=[v for v in f if v['stable']>=0]
    c=[v for v in rr if 'done' in v]
    return dict(n=len(m),fall=len(f),up=len(u),again=sum(v['relapse']>=0 for v in f),
        served=sum(v['served']>=0 for v in f),time=j.median([.02*(v['stable']-v['fall']) for v in u]),
        head=j.median([v['head_ns'] for v in f]),blocked=sum(v['blocked']>=0 for v in m),
        seat=len(c),down=sum(int(v['fall']) for v in c),done=sum(int(v['done']) for v in c))
if __name__=='__main__':
    print(len(params),flush=True)
    assert len(params)==52
    ks=[]
    for mode,net in [(-1,0),(0,0),(1,0),(1,1),(1,2)]:
        k=initial.copy();k[0]=mode;k[27]=net
        if mode==0:k[23:27]=[16,4,12,5]
        ks.append(k)
    sys.path.insert(0,str(root.parent))
    start=time.time()
    with ProcessPoolExecutor(9,initializer=init) as pool:
        rows=list(pool.map(probe,[(job,ks) for job in cohort(111031000,192)]))
        for rr in zip(*rows):print(summary(rr))
        print(time.time()-start)

