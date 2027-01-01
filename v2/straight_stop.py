"""Add an isolated A47 rebound observer to a primary motion controller.
Only meaningful for a primary that records s[3819:3822] and exposes current
authority in s[3800]. The motion policy wins in any overlapping episode.
"""
from . import trial as t,assemble
from .b import b30,b39
import gzip,sys,json
from pathlib import Path

PARAMS=[10.,.062,.126,.18,2.05,.066,.10,.35,.135,.72,.80,.055]
DIGEST='341257e7ad20d373bfff7362f853870ff27e70199a8415325f96dc212360de50'
def parent():
    b=gzip.decompress((t.ROOT/"v2/cross_inputs/a47-341257e7ad20.c.gz").read_bytes())
    if t.sha(b)!=DIGEST or not b.startswith(t.BASE.encode()):raise ValueError("A47 hash")
    return b.decode()

def with_brake(primary,brake=None,knobs=None):
    assert primary.startswith(t.BASE) and primary.count("API int adaptive(")==1
    assert (brake is None)==(knobs is None)
    second=parent() if brake is None else brake
    assert second.startswith(t.BASE)
    q=second[len(t.BASE):]
    # A63 owns 247 (the second, crest-based arming decision). The stored
    # handoff flag must remain outside that observer's 0..250 state.
    latch='a[295]' if 'a[247]' in q else 'a[247]'
    assert latch not in q
    # A47 stores only the rebound state in this part of the walk buffer.
    q=q[:q.index("static double cfgA")]+"""
static int after_drive(double*s,const double*o,double*u){
    double *a=s+3200;
    const double k[12]={"""+",".join(map(str,PARAMS if knobs is None else knobs))+"""};
"""+q[q.index("    double body[200],tr[10];"):]
    mark="    if(!braking)a[246]=0.;" if brake is None else "    int braking=tr[1]>0.;"
    assert q.count(mark)==1
    q=q.replace(mark,mark+"""
    if(s[3800]>0.)a[247]=1.;
    else if(!braking)a[247]=0.;
    if(a[247]){
        a[0]=a[28]=0.;
        for(int j=1;j<=14;j++)a[j]=0.;
        return APPLIED;
    }""".replace('a[247]',latch))
    q=q.replace('    if(a[20]==0.)a[21]=a[19];',"""    if(!s[3820])s[3821]=s[3819];
    s[3820]+=1.;
    s[3800]=a[0];""")
    if q.count('s[3820]+=1.')!=1:raise ValueError("state ABI")
    return primary.replace('API int adaptive(','static int primary_drive(')+q+"""
API int adaptive(const double*p,double*s,const double*o,double*u){
    int r=primary_drive(p,s,o,u);
    if(r||s[0]!=NORMAL){
        for(int i=3200;i<3496;i++)s[i]=0.;
        return r;
    }
    return after_drive(s,o,u);
}
"""
def main(name,base):
    if base in ('B30','B39'):
        m=b30 if base=='B30' else b39
        src,k=m.source(),m.variants()[base]
    else:
        path=t.OUT/'proposals'/base
        src=(path/'source.c').read_text('utf8')
        k=json.loads((path/'knobs.json').read_bytes())[base]
    assemble.package(t.OUT/'proposals'/name,with_brake(src),name,k,
        dict(motion=base,brake='A47/v05',motion_hash=t.sha(src.encode()),brake_hash=DIGEST))
if __name__=='__main__':main(*sys.argv[1:])
