"""Optional offline closed-loop gain refresh using A33/A34 onboard states.

The recorded controller output must replay exactly before the corresponding
onboard state is considered for the teacher. No simulator truth is used.
"""
from .entry import *
from sim.native import verify
from terrain.bench import commands
from .balanced import teacher_rows, additional, samples, prepare, metric, centres, local, check,pack
from .slip import trace
from .develop import observation

def replay():
    s=pivot(fixed())
    before='    double q[51],zq[ACT_DIM],answer[14]={0};'
    assert s.count(before)==1
    s=s.replace("static double cfgA[12];","static double capture[51]; static int acted;\nstatic double cfgA[12];")
    s=s.replace(before,"memcpy(capture,desired,sizeof(capture));acted=1;\n"+before)
    s+="""
    API int queryA(const double*p,const double*o,const double*target,int n,double*out){
        double s[4096]={0},u[14]; int used=0;
        for(int t=0;t<n;t++){
            acted=0;
            if(adaptive(p,s,o+t*61,u))return -1;
            for(int i=0;i<14;i++)if((double)(float)u[i]!=target[t*14+i])return -t-2;
            if(acted){
                memcpy(out+used*51,capture,sizeof(capture));
                used++;
            }
        }
        return used;
    }"""
    dll=ct.CDLL(str(compile_text("replayv2a",s)))
    dll.tune.argtypes=[ct.c_void_p]
    dll.queryA.argtypes=[ct.c_void_p,ct.c_void_p,ct.c_void_p,ct.c_int,ct.c_void_p]
    params=np.fromfile(PKG/"constants.bin",dtype="<f8")
    assert sha((PKG/"constants.bin").read_bytes())==verify()[1]["sha256"]["constants.bin"]
    dial=np.array(drive()['h01'],float)
    dll.tune(dial.ctypes.data)
    def test(name,row):
        y=trace(name,row)
        cmd=commands(row["seed"],row["task"])[0]
        o=observation(y,cmd)
        u=np.ascontiguousarray(y[:,50:64])
        out=np.empty((len(y),51))
        n=dll.queryA(params.ctypes.data,o.ctypes.data,u.ctypes.data,len(y),out.ctypes.data)
        assert n>=0,(n,key(row))
        assert n==row['trigger']
        return out[:n].copy()
    return test

def corpus():
    f=OUT/'a34'/'overlay.npz'
    if f.exists():
        with np.load(f) as z:return z["xy"]
    test=replay()
    parts=[]
    for n in ('a33','a34'):
        assert (OUT/n/'complete.json').exists()
        for q in read(n):
            if q['actor']!='h01' or q['refused']:continue
            parts.append(test(n,q))
    d=np.concatenate(parts)
    assert np.isfinite(d).all()
    xy=teacher_rows(d)
    np.savez(f,xy=xy)
    print('expert observations',len(d),sha(xy.tobytes()),flush=True)
    return xy

def train(path,n=768,dim=12,nn=1800,reg=.0004,lamb=6.):
    start=time.time()
    data=np.array(np.vstack((samples("a03"),additional(),corpus())),dtype=float)
    data=data[(np.abs(data[:,3])<.24)&(np.abs(data[:,4])<.225)]
    rng=np.random.default_rng(454)
    idx=rng.permutation(len(data))
    train=data[idx[6000:]];test=data[idx[:6000]]
    mu,sd,z=prepare(train[:,:51]);sd[49:51]*=1.65
    z=(train[:,:51]-mu)/sd
    p=metric(z,dim);xx=z@p
    a=np.column_stack((np.ones(len(z)),z))
    c=centres(xx,n)
    coef,sh=local(a,train[:,51:],c,xx,nn,reg,lamb)
    out=OUT/"a34"/(path+'.npz')
    assert not out.exists()
    np.savez(out,mu=mu,sd=sd,p=p,c=c,w=coef,sh=sh)
    tz=(test[:,:51]-mu)/sd
    check(np.column_stack((np.ones(len(tz)),tz)),test[:,51:],c,tz@p,coef,sh)
    print(n,dim,nn,path,time.time()-start,flush=True)

def refreshed():
    return pack(OUT/"a34"/"balance2.npz")

def variants():
    return {f'x{i:02}':[.29,.062,0.,authority,0.,9.,9.,10.,.117,temp,sc,.06]
            for i,(authority,temp,sc) in enumerate(itertools.product(
                (.12,.14,.18,.22), (.42,.72,1.1),(.55,.8)))}

if __name__=="__main__":
    name=sys.argv[1]
    if name=='fit':
        train("balance2")
    elif name=='check':
        test=replay()
        for n in ('a33','a34'):
            v=next(q for q in read(n) if q['actor']=='h01' and q['trigger']>20)
            print(n,test(n,v).shape)
    else:
        d=challenge();b=fixed();blob=refreshed()
        run(name,dict(code=None,**variants()),list(d),cushion(b,blob),initializer=init_panel,
            extra={'data_sha':sha(blob),'beta':b.tolist()})
        for k,r in data(name)["code"].items():assert r['trajectory']==d[k]['trajectory'],k
        summarize(name)

