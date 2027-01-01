"""Estimate causal observer from measured history using only development rolls."""
from .records import *
from . import panel_trace,policy
from .quad import vector

def cparts():
    return "\n".join((policy.DIR/p).read_text(encoding="utf-8-sig") for p in ("observer.h","prospect.h"))

def probe(parts=None):
    s=(PKG/"controller.c").read_text(encoding="utf8")+"\n"+(parts if parts is not None else cparts())+"""
API int probes(const float*y,double*out,int len){
    double a[296]={0};
    int n=0;
    for(int i=0;i<len;i++){
        double o[51],x[200],p[10];
        for(int j=0;j<51;j++)o[j]=(double)y[i*51+j];
        observeA(a,o,x);
        if(!trendA(a,o,p))continue;
        if(fabs(o[3])>.168 || fabs(o[4])>.154 || p[6]>.20)continue;
        double*d=out+(n++)*211;
        d[0]=(double)i;
        for(int j=0;j<10;j++)d[1+j]=p[j];
        for(int j=0;j<200;j++)d[j+11]=x[j];
    }
    return n;
}
"""
    dll=ct.CDLL(str(compile_text("v2a_probe",s)))
    target=dll.probes; target.argtypes=[ct.c_void_p,ct.c_void_p,ct.c_int]
    def process(o):
        v=np.ascontiguousarray(o,dtype="f")
        buf=np.empty((len(v),211))
        n=target(v.ctypes.data,buf.ctypes.data,len(v))
        return buf[:n].copy()
    return process

def panel(ref):return ref in ("x04","x05","x08","x09","x10")
def events(ref,parts=None):
    if parts is None:parts=cparts()
    tag=sha(parts.encode())[:12];f=OUT/f"{ref}-full-o-{tag}.npz"
    if f.exists():
        with np.load(f) as z:
            r=rows() if ref=="train" else list(read(ref))
            return r,z['ids'],z['t'],z['p'],z['x']
    fun=probe(parts)
    obs=[]
    if panel(ref):
        gen=panel_trace.get(ref)
    else:
        r,o=all_records(ref)
        assert (o[:,52,5]<-.90).all(), 'wait for complete observation cache'
        gen=((a,o[i,:a['ticks']]) for i,a in enumerate(r))
    rows0=[]
    for i,(a,y) in enumerate(gen):
        rows0.append(a)
        v=fun(y)
        if len(v):obs.append(np.column_stack((np.full(len(v),i),v)))
    m=np.vstack(obs)
    ids=m[:,0].astype('i');t=m[:,1].astype('i');p=m[:,2:12];x=m[:,12:]
    np.savez(f,ids=ids,t=t,p=p,x=x)
    return rows0,ids,t,p,x

if __name__=="__main__":
    for ref in sys.argv[1:]:
        r,i,t,p,x=events(ref);print(ref,len(r),len(np.unique(i)),len(i),x.shape,flush=True)

