"""Additional time-resolved q09 sensor diagnosis for the two disclosed
development cases, without any alteration to the controller or scoring.
"""
from .screen import *
from . import b76
from .prepare import obs
from .archive import create
from .probe import data
from v2 import check
from pathlib import Path
WATCH="""
API void inspect_trigger(const double* o,int n,double*w){
    double a[296]={0.};
    for(int i=0;i<n;i++,o+=51,w+=15){
        double h[296];memcpy(h,a,sizeof(h));
        w[0]=assess_b(o,h);
        w[1]=h[105];w[2]=h[80];w[3]=h[50];
        w[4]=o[3];w[5]=o[4];w[6]=o[1];w[7]=o[2];
        w[8]=o[3]+clip1(.06*(o[2]*o[4]-o[1]*o[5]),.09);
        w[9]=h[34];w[10]=sqrt(h[107]);
        w[11]=wake_b(o,a);w[12]=a[109];
        FootB l=foot_b(o,0),r=foot_b(o,1);
        w[13]=l.down-r.down;w[14]=.036*(l.reach+r.reach-12.);
    }
}
"""
def run(name,base):
    path=OUT/name;path.mkdir(exist_ok=False)
    refs=[r for r in data(OUT/base) if r['actor']=='code']
    assert len(refs)==2 and {r['seed'] for r in refs}=={9626028,9626950}
    cases=list(map(key,refs))
    d=dict(stage='counterexample',command='python -m v2.b.focus_signals COPY '+base,args=[name],launched_at=time.time(),cases=cases,
           head=subprocess.check_output(['git','rev-parse','HEAD'],text=True).strip(),script=digest(Path(__file__).read_bytes()),
           reference=digest((OUT/base/'stats.jsonl').read_bytes()),variants={'shadow':dict(k=b76.variants(),source=b76.C_SHA256)})
    (path/'design.json').write_text(json.dumps(d,indent=1))
    dll=load_dll(b76.source()+'\n'+WATCH)
    dll.inspect_trigger.argtypes=(ct.c_void_p,ct.c_int,ct.c_void_p)
    dll.inspect_trigger.restype=None
    k=np.array(next(iter(b76.variants().values())),dtype=float)
    dll.tune(k.ctypes.data)
    b=Bench(adaptive=False); rows=[]
    for old in refs:
        r,y,_=b.run(*key(old),actor='code',trace=True)
        assert r['trajectory']==old['trajectory']==digest(y)
        o=np.ascontiguousarray(obs(r,y),dtype=float)
        w=np.zeros((len(o),15))
        dll.inspect_trigger(o.ctypes.data,len(o),w.ctypes.data)
        assert not np.any(w[:,11])
        r['fields']='risk vibration slow fast gx gy pitch_rate yaw_rate lead idle agepeak wake latch sole_mm reach'.split()
        r['first_row']=230;r['observed']=w[230:].round(6).tolist()
        rows.append(r)
        print(r['seed'])
        for i in range(245,min(len(w),285),5):print(i,*w[i,:].round(3))
    (path/'stats.jsonl').write_text(''.join(json.dumps(r,separators=(',',':'))+'\n' for r in rows))
    end=dict(seconds=time.time()-d['launched_at'],n=len(rows),sha256=digest((path/'stats.jsonl').read_bytes()))
    (path/'complete.json').write_text(json.dumps(end,indent=1))
if __name__=='__main__':run(*sys.argv[1:])
