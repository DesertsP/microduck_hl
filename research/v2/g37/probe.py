"""Observe first intervention without altering G37 outputs."""
from v2.rescue.repaired import versions
from v2 import trial as t
import ctypes as ct, gzip,json
from pathlib import Path
HERE=Path(__file__).resolve().parent
CASES=[(9658026,"stickR","mat","all"),(9658043,"long16","mat","base")]
if __name__=="__main__":
    s,k=versions(["G37"])["G37"]
    src=s.replace("API int adaptive(","static double logx[8]; API double observed(int i){return logx[i];}\nAPI int adaptive(").replace("if(wake_b(o,a))a[22]=218.+13.;","""
    double incl=o[3]*o[3]+o[4]*o[4];
    a[107]=fmax(incl,.997*a[107]);
    if(wake_b(o,a)){
        if(!a[20]){
            double x[8]={a[19],sqrt(a[107]),k[3]*(.18-4.*s[160]-.18*s[161]),s[168],s[590],o[3],o[4],o[48]};
            memcpy(logx,x,sizeof(x));
        }
        a[22]=218.+13.;
    }""")
    t.initialize(src,{"G37":k},None,True)
    f=t.sim.ctrl.observed
    f.restype=ct.c_double
    with gzip.open(HERE.parent/"evidence/F10/stats.jsonl.gz") as stream:
        old={r['seed']:r for r in map(json.loads,stream) if r["actor"]=="G37" and (r["seed"],r["task"],r["kind"],r["stress"]) in CASES}
    rows=[]
    for case in CASES:
        r,=t.work(case)
        assert r['trajectory']==old[case[0]]['trajectory'] and r['fall']
        rows.append(dict(case=case,sha=r['trajectory'],**dict(zip('call sway turn offset mode pitch roll vx'.split(),map(f,range(8))))))
    print(rows)
    with (HERE/'probe.json').open('x') as out:json.dump(rows,out,indent=2)
