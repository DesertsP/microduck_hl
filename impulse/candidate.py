"""Compose a single static controller. There is no configurable switch at runtime."""
from .branch import *
STEP=[1.3,3.5,.06,50,.39,1.,0.,.96,0.,0.,0.,0.,0.,.43,.0,.95,.16,.2,0.,1.11,.70,.26]
def locked(src,params):
    return src.split('static double params_r[64];')[0]+"""
static const double gains_r[64]={"""+','.join(map(str,params))+"""};
API int candidate(const double*p,double*s,const double*o,double*u){
    return save_r(p,s,o,u,gains_r);
}
"""
def analyze(name):
    from collections import Counter
    rows=read(name)
    for mode in ['walk','full']:
        results=Counter()
        for c,r in rows:
            b,z=r[mode+'_base'],r[mode+'_test']
            a=r['full_base']
            results.update(dict(falls=b['fall'],after=z['fall'],saved=b['fall'] and not z['fall'],
              passed=b['fall'] and z['success'],lost=not b['fall'] and z['fall'],miss=b['success'] and not z['success'],
              truncated=not b['fall'] and z['fall'] and b['refuse']>=0,
              no_guard=not b['fall'] and z['fall'] and b['refuse']<0,
              physically_fallen=not b['fall'] and z['fall'] and a['fall'],
              changed=b['hash']!=z['hash'],before=b['prefix']!=z['prefix'],
              same_safe=not b['fall'] and z['trigger']>0,added=not b['hard'] and bool(z['hard'])))
        print(mode,results)
        (OUT/name/(mode+'.json')).write_text(dump(results))
if __name__=='__main__':
    execute('sector',grid(8155000,1296,[.25,.4,.55,.68]),['base','test'],['full','walk'],9,locked(build('sector'),STEP))
    analyze('sector')

