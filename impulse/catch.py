"""Perturb each sagittal actuator in the terminal rise phase, then test full missions."""
from .fusion import *
from .recovery import Sequence,entry,packet
from .resume_search import meets
import impulse.recovery as rec
def with_catch(src,config=None,version=None):
    if config is None:
        select="""static double rise_r[8];
API void joint_r(const double*a){memcpy(rise_r,a,sizeof(rise_r));}
"""
    else:select='static const double rise_r[8]={'+','.join(map(str,config))+'};\n'
    base=version if version is not None else cfile('rejoin')
    return src+'\n'+cfile('rise_step')+select+base.replace('    if(s[2])r[6]=1.;','''    if(!ret&&test)ret=landing_r(p,s,o,u,rise_r);
    if(s[2])r[6]=1.;''')
def boot(src):
    global sim
    rec.service=with_catch
    sim=Sequence(src)
    sim.dll.joint_r.argtypes=[ct.c_void_p];sim.dll.joint_r.restype=None
def check(job):
    c,k,t,param=job
    arg=np.array(param,'d');assert len(arg)==8
    sim.dll.joint_r(arg.ctypes.data)
    y,z,log,s,x,seg,off=sim.simulate(c,'test',length=t+197,extra=packet(c,k,'ok'))
    at=first(log[:,0]==5)
    if at!=t:raise ValueError((at,t))
    tilt,yaw=angles(y)
    return [int(s[9]),first(log[:,0]==6),round(float(tilt[t+82:t+180].max()),3),
            int(s[3551]),round(float(abs(np.diff(y[t+74:t+180,50:64],axis=0)).max()),5)]
def probe(name,source,cases,params,workers=5):
    folder=OUT/name;folder.mkdir(exist_ok=False)
    (folder/'design.json').write_text(dump(dict(cases=cases,params=params,sha=sha(with_catch(source).encode()))))
    start=time.time();records=[]
    with ProcessPoolExecutor(workers,initializer=boot,initargs=(source,)) as p:
        for param in params:
            vals=list(p.map(check,[(c,k,t,param) for c,k,t in cases],chunksize=2))
            records.append(vals)
            print(name,param,sum(z[1]>=0 for z in vals),round(time.time()-start),flush=True)
    (folder/'end.json').write_text(dump(dict(episodes=len(params)*len(cases),records=records)))
def failures():
    return [(z['case'],z['kind'],z['at']) for z in json.loads((OUT/'reentry/rise_audit.json').read_bytes())]
def trial():
    opts=[]
    for j in range(5):
        for gain in [.12,-.12,.27,-.27]:
            a=[.085,.10,8.,0.,0.,0.,0.,0.];a[3+j]=gain;opts.append(a)
    probe('joint1',fused(),failures(),opts)
if __name__=='__main__':trial()


