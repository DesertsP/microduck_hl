"""Compose at most one forward correction and the pinned B30 recovery.
Compute q09 once and apply at most one correction. The primary controller's own
correction takes priority, and release is via its bounded handoff. Both
observers run only on public history. No task, seed or terrain mode input.
"""
from pathlib import Path
from . import trial as t,bridge
from .b import b30
import argparse,json

def with_b30(primary, module=b30):
    common=t.BASE
    assert primary.startswith(common)
    b=module.source()
    assert b.startswith(common)
    b=b[len(common):]
    header=bridge.old('support.h')
    if header in primary:
        assert b.count(header)==1
        b=b.replace(header,'')
    # Avoid collisions with the other actuator model.
    for key in ('stance_b','gain_b','feature_b','kb','inertia_b','wake_b','fire_b','assess_b',
                'vibration_b','vibration_gain_b','screen_b','grid_b','inspect_b','sb_model','sb_idx'):
        import re
        b=re.sub(r'\b'+key+r'\b','post_'+key,b)
    i=b.index('static double post_kb')
    j=b.index('}',b.index('API void tune(',i))
    k=next(iter(module.variants().values()))
    b=b[:i]+"static const double post_kb[12]={"+",".join(map(str,k))+"};\n"+b[j+1:]
    h=b.index('API int adaptive(')
    q=b[b.index('    a[19]+=1.;',h):]
    q=q.replace('    if(!a[20])a[21]=a[19];','''    if(!a[20])a[21]=a[19];
    if(!s[3820])s[3821]=s[3819];
    s[3820]+=1.;''').replace('    a[22]-=1.;','    s[3800]=a[0];\n    a[22]-=1.;')
    post=b[:h]+"""
/* The post-turn observer owns offsets 3500..3795. */
static int after_turn(double*s,const double*o,double*u,int primary_active){
    double*a=s+3500;
    const double*k=post_kb;
"""+q.replace('    if(a[22]<=0.)','    if(primary_active){a[22]=0.;return APPLIED;}\n    if(a[22]<=0.)')
    h=primary.index('API int adaptive(')
    # The primary interface increments h[3819], owns h[3800] and calls
    # control(p,s,o,u) once. Any lockout preempts the post-turn observer.
    assert 'a[19]+=1.' in primary[h:] and 'a[20]+=1.' in primary[h:]
    return primary[:h]+primary[h:].replace('API int adaptive(','static int core_v2(',1)+post+"""
API int adaptive(const double*p,double*s,const double*o,double*u){
    int code=core_v2(p,s,o,u);
    if(code||s[0]!=NORMAL)return code;
    return after_turn(s,o,u,s[3800]>0.);
}
"""

def package(path,src,actor,knobs,origin):
    assert src.startswith(t.BASE) and len(knobs)==12 and len(set([actor,'code','export','execution']))==4
    assert src.count('API int adaptive(')==1
    assert src.count('API void tune(')==1
    t.compile_text("v2ctrl",src)
    path.mkdir(exist_ok=False,parents=True)
    (path/"source.c").write_bytes(src.encode())
    t.put(path/"knobs.json",{actor:knobs})
    t.put(path/"proposal.json",dict(actor=actor,source=t.sha(src.encode()),origin=origin,stage='development'))

def main():
    p=argparse.ArgumentParser()
    p.add_argument('name')
    p.add_argument('batch')
    p.add_argument('variant')
    p.add_argument('--post',action='store_true')
    a=p.parse_args()
    d=t.ROOT/'v2/evidence'/a.batch
    meta=json.loads((d/'design.json').read_bytes())
    assert meta['stage']!='frozen'
    src=(d/'source.c').read_text('utf8')
    assert t.sha(src.encode())==meta['controller']
    if a.post:src=with_b30(src)
    package(t.OUT/'proposals'/a.name,src,a.name,meta['variants'][a.variant],
            dict(batch=a.batch,actor=a.variant,post=a.post))
if __name__=='__main__':main()
