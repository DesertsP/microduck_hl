"""No simulation or teacher. Check call semantics against scalar double algebra.
Use the exact compiler and package headers. Never replace an evaluator or its physics."""
import ctypes as ct
from pathlib import Path
import sys,json
import numpy as np
from . import frozen, direction
from .build import compiler

PROBE="""
API int numerical(double *v,const double *p){
    double a=v[0],b=v[1],c=v[2];
    v[3]=clip1(a*p[16],.24);
    v[4]=bound((a-.029)*25.,0.,1.);
    v[5]=clip1(a-b,c);
    v[6]=bound(a,-b,b);
    v[7]=bound(a,b-c,b+c);
    v[8]=bound(a*a+c*c,.6,1.4);
    v[9]=bound((b+2.-c)/2.,0.,1.);
    v[10]=bound(a/p[16],0.,1.);
    v[11]=clip1(a*.5,.24);
    v[12]=dead(a,b);
    v[13]=bound(fabs(a+.043*b)*16.,0.,1.);
    v[14]=atan2(a,-b);
    return 0;
}
"""

def check(root):
    lib,p=frozen.open_package(root)
    file=root/"controller.c"
    code=file.read_text(encoding="ascii")
    f=direction.library(code+PROBE,"abi_audit").numerical
    f.argtypes=[ct.c_void_p]*2
    rng=np.random.default_rng(771906)
    z=np.zeros((4096,15))
    z[:,:3]=rng.uniform([-.7,.01,.03],[.7,.3,1.2],(len(z),3))
    z[0,:3]=.0387,.2,.3
    for row in z:
        f(row.ctypes.data,p[464:].ctypes.data)
    a,b,c=z[:,:3].T
    k=p[480]
    clip=np.clip
    gold=np.column_stack((
        clip(a*k,-.24,.24),clip((a-.029)*25,0,1),clip(a-b,-c,c),clip(a,-b,b),
        clip(a,b-c,b+c),clip(a*a+c*c,.6,1.4),clip((b+2-c)/2,0,1),
        clip(a/k,0,1),clip(a*.5,-.24,.24),np.sign(a)*np.maximum(0,abs(a)-b),
        clip(abs(a+.043*b)*16,0,1),np.arctan2(a,-b)))
    diff=abs(gold-z[:,3:])
    assert np.isfinite(diff).all()
    counts=(diff>1.e-12).sum(0)
    if "#define bound(" in code:
        assert not np.any(counts),counts
    return dict(folder=root.as_posix(),source=frozen.digest(file),n=len(z),
        failures=counts.tolist(),maximum=diff.max(0).tolist(),actual=z[0].tolist(),expected=gold[0].tolist())

if __name__=="__main__":
    result=dict(compiler=frozen.digest(compiler()),packages=[check(Path(f)) for f in sys.argv[2:]])
    for r in result["packages"]:
        print(r["folder"],r["failures"])
    with (Path("experiment01/evidence")/(sys.argv[1]+".json")).open("x") as f:
        json.dump(result,f,indent=2)
