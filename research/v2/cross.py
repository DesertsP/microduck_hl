"""Full closed-loop 2×2. A13/b05 and B11/b120_0.4_0.64_0.88.
The gate owns the duration of authority. The selected action owns gain and
slew. Diagonal configurations must reproduce their original trajectories.
"""
from .trial import *
import gzip
from pathlib import Path

A=[.095,.025,1.,.14,.14,.18,400.,1.,.24,.72,1.,1.]
B=[.06,.4,.025,.88,1.2,.64,140.,14.,.52,.15,0.,.126]
ARCH=ROOT/"v2/cross_inputs"
HASH=["8e738ff8b4ae6024f8a9e8a94c361647ae509afdd3ad54fdd5bc665e8e7d0cba",
      "5a8c06c2fb2e9aeebb9136a7cb1aff82ba7f6939e8b181d721db476af58de3fd"]

def source():
    a,b=[gzip.decompress((ARCH/(h[:12]+".c.gz")).read_bytes()).decode() for h in HASH]
    if not all(x.startswith(BASE) and sha(x.encode())==h for x,h in zip((a,b),HASH)):
        raise ValueError("bad parent source")
    prefix=a[:a.index("static double cfgA")]+b[len(BASE):b.index("static double kb")]
    laws=b[b.index("static int wake_b"):b.index("API int adaptive")]
    gate_a=a[a.index("    /* Trigger only"):a.index("    double desired")]
    gate_b=b[b.index("    a[19]+=1.;",b.index("API int adaptive")):b.index("    double b[14];",b.index("API int adaptive"))]
    gate_b=gate_b.replace("a[0]=k[5]*bound","a[0]=bound")
    action_a=a[a.index("    double desired"):a.index("    if(allocate(u))",a.index("    double desired"))]
    action_b=b[b.index("    double b[14];",b.index("API int adaptive")):b.index("    if(allocate(u))",b.index("API int adaptive"))]
    return prefix+"""
static const double ka[12]={"""+",".join(map(str,A))+"""};
static const double kb[12]={"""+",".join(map(str,B))+"""};
static int gateB,actB;
API void tune(const double*k){gateB=(int)k[0];actB=(int)k[1];}
"""+laws+"""
API int adaptive(const double*p,double*s,const double*o,double*u){
    double*a=s+3800;
    int ret=control(p,s,o,u);
    if(ret||s[0]!=NORMAL)return ret;
    if(gateB){
        const double*k=kb;
"""+gate_b+"""
    }else{
        const double*k=ka;
"""+gate_a+"""
    }
    if(actB){
        const double*k=kb;
        a[0]*=k[5];
"""+action_b+"""
        /* A's release history is normalised before the next observation. */
        if(!gateB)a[0]/=k[5];
    }else{
        const double*k=ka;
        int moving=gateB?(o[48]>.05):(a[29]>=20. && o[48]>.025 && fabs(o[49])<=.08 && fabs(o[50])<1.9);
"""+action_a+"""
    }
    if(allocate(u))return lockout(s,10);
    inside(s,u,1.);
    return APPLIED;
}
"""
def knobs():
    return {c+d:[i,j]+[0.]*10 for i,c in enumerate("AB") for j,d in enumerate("AB")}

def smoke():
    src=source()
    for i,(label,k) in enumerate((("AA",A),("BB",B))):
        original=gzip.decompress((ARCH/(HASH[i][:12]+".c.gz")).read_bytes()).decode()
        c=bench.Bench(adaptive=False)
        install(c,original)
        w=bench.Bench(adaptive=False)
        install(w,src)
        seen=0
        db=OUT/("a/a13" if not i else "b/b11")
        for r in map(json.loads,(db/"stats.jsonl").open()):
            if r["actor"]!=("b05" if not i else "b120_0.4_0.64_0.88") or not r["trigger"]:
                continue
            key=tuple(r[f] for f in gate.KEY)
            if not 9610000<=key[0]<9650000:raise ValueError(key)
            ref=c.run(*key,actor="adaptive",knobs=k)
            out=w.run(*key,actor="adaptive",knobs=knobs()[label])
            if ref["trajectory"]!=out["trajectory"] or ref["trajectory"]!=r["trajectory"]:
                raise ValueError((label,key,ref["trajectory"],out["trajectory"],r["trajectory"]))
            seen+=1
            if seen==8:break
        print(label,seen,flush=True)
        if seen!=8:raise ValueError("need 8 interventions")

if __name__=="__main__":
    p=argparse.ArgumentParser()
    p.add_argument("name")
    p.add_argument("--workers",type=int,default=6)
    a=p.parse_args()
    if a.name=="smoke":
        smoke()
    else:
        begin(a.name,cases("main",9640500,64),dict(code=None,**knobs()),source(),a.workers,args=["v2.cross",*sys.argv[1:]])
