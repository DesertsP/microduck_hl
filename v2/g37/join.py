"""Compile only the frozen RR01 command mapper into the selected G37 controller."""
from pathlib import Path
import json
from .run import HERE,build,require,digest,t,replace
from rr.controller import HERE as RR, walk

def compose(name="joint"):
    frozen=json.loads((HERE/"lock.json").read_bytes())
    src,k=build(name)
    require(frozen["inputs"][name]==[digest(src.encode()),k],"parent drift")
    require(src.startswith(t.BASE) and src.count("API int adaptive(")==1,"wrong base")
    config=json.loads((RR/"config.json").read_bytes())
    reverse=walk(*config["walk"])
    proof=json.loads((RR/"evidence/holdout/design.json").read_bytes())
    require(reverse.startswith(t.BASE) and digest(reverse.encode())==proof["sha256"]["walk"]
            and reverse.encode()==(RR/"evidence/standalone/source.c").read_bytes(),"RR01 drift")
    mapper=reverse[len(t.BASE):]
    mapper=replace(mapper,"API void tune(const double*k){(void)k;}","")
    mapper=replace(mapper,"API int adaptive(const double*p,double*s,const double*o,double*u){",
        "static int rr_command(double*s,const double*o,double*z){")
    mapper=replace(mapper,"double *m=s+3830;","double *m=s+3700;")
    require(mapper.count("return control(p,s,o,u);")==2,"unexpected bypass")
    mapper=mapper.replace("return control(p,s,o,u);","return 0;")
    mapper=replace(mapper,"double z[61];memcpy(z,o,sizeof(z));","memcpy(z,o,61*sizeof(double));")
    mapper=replace(mapper,"""    if(!s[3820])s[3821]=m[0];
    s[3820]++;
    return control(p,s,z,u);""","""    return 1;""")
    marker="API int adaptive("
    src=replace(src,marker,mapper+"\n"+marker)
    # Keep the original observation for the G37 estimator. RR01 has no access to joint outputs.
    src=replace(src,"    int ret=control(p,s,o,u);","""    /* s[3700..3733] RR01 private, [3734] RR01 activation counter.
       [3800..4095] stays with G37. One owner for each output frame. */
    double mapped[61];
    int pulse=rr_command(s,o,mapped) && a[22]<=0.;
    int ret=control(p,s,pulse?mapped:o,u);""")
    src=replace(src,"    a[19]+=1.;","""    a[19]+=1.;
    if(pulse){
        s[3734]+=1.;
        if(!a[20])a[21]=a[19];
        a[20]+=1.;
    }""")
    require(src.count("API void tune(")==1 and src.count("API int adaptive(")==1 and
            "rr_command" in src and "s+3830" not in src and "RR_HIP" not in src,"dispatch")
    return src,k

if __name__=="__main__":
    src,k=compose()
    t.verify()
    t.compile_text("v2ctrl",src)
    print(digest(src.encode()),k)
