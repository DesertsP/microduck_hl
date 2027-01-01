"""First-intervention headroom on the fixed B76 development cohorts.
A candidate with an extra veto cannot differ from its parent before that
decision. If refused it stays on q09 within the whole active segment.
This estimates benefit only. Independently re-run actual finalists.
"""
from .tracking import signals,create,HERE,OUT
from .screen import *
from .policy import PKG
from . import b76
from v2 import check

HO="""
API int state_before_b(const double*p,const double*in,int n,double*state){
    double o[61]={0},u[14];
    for(int i=0;i<n;i++){
        memcpy(o,in+51*i,51*sizeof(double));
        if(adaptive(p,state,o,u))return -2;
        if(state[3820]>0.)return i;
        if(i+1<n)for(int j=0;j<14;j++)if((float)u[j]!=(float)in[51*(i+1)+34+j])return -3;
    }
    return -1;
}
"""
def replay(label):
    model=load_dll(b76.source()+'\n'+HO)
    model.state_before_b.argtypes=(ct.c_void_p,ct.c_void_p,ct.c_int,ct.c_void_p)
    model.state_before_b.restype=ct.c_int
    par=np.fromfile(PKG/'constants.bin',dtype='<f8')
    k=np.asarray(next(iter(b76.variants().values())),dtype=float)
    model.tune(k.ctypes.data)
    rows=[]
    manifest=json.loads((HERE/'evidence'/(label+'.json')).read_bytes())
    for name in manifest['cohorts']:
        for x,r,o in signals(name):
            s=np.zeros(4096)
            i=model.state_before_b(par.ctypes.data,o.ctypes.data,len(o),s.ctypes.data)
            if i!=len(o)-1:raise ValueError((key(x),i,len(o)))
            q=check.pair(x,r)
            rows.append(dict(cohort=name,case=key(x),yaw=s[160],filtered=s[161],side=s[168],lateral_rate=s[167],
                steer=s[590],authority=s[3800],mode=s[3909],corr=k[3]*(.18-4.*s[160]-.18*s[161]),
                onset=i,peak=float(np.sqrt(s[3907])),low=x['tilt']<8.,lag=x['lag'],imu=x['imu'],saved=q['rescued'],full=q['full_rescue'],
                gain=q['gained'],loss=q['lost'],preserved=q['on_success'],fall=q['base_fall']))
    assert len(rows)==manifest['overall']['totals']['active']
    create(OUT/(label+'-peak.json'),json.dumps(rows,allow_nan=False).encode())
    return rows
def evaluate(label):
    src=OUT/(label+'-peak.json')
    rows=json.loads(src.read_bytes()) if src.exists() else replay(label)
    out=[]
    for c,b,h in [(.70,.095,.14),(.56,.075,.14),(.76,.12,.135),(.70,.095,.13),(.56,.075,.13),(.8,.15,.14)]:
        m=[d for d in rows if d['mode']!=1 or (d['peak']<=h and (d['steer'] or (abs(d['corr'])<=c and abs(d['side'])<=b)))]
        mat=[d for d in m if d['case'][2]=='mat']
        delta=Counter()
        for v in m:delta[v['cohort']+'_'+v['case'][2]]+=v['gain']-v['loss']
        q=dict(corr=c,side=b,peak=h,n=len(m),**{k:sum(v[k] for v in m) for k in ('saved','full','gain','loss','preserved')},
               mat_saved=sum(v['saved'] for v in mat),mat_full=sum(v['full'] for v in mat),negative=dict(-delta))
        print(c,b,q,flush=True);out.append(q)
    hp=HERE/'evidence'/(label+'.json')
    create(HERE/'evidence'/(label+'-peak.json'),(json.dumps(dict(source=digest(Path(__file__).read_bytes()),parent=digest(hp.read_bytes()),
        first_decision_sha256=digest(src.read_bytes()),analytical_only=True,grid=out),indent=1)+'\n').encode())
if __name__=='__main__':evaluate(sys.argv[1])
