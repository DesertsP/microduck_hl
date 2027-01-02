"""Paired speed ablation inside one arbitration package. Development only.

Replay every triggered/changed case in full physics. Inactive episodes cannot
change since the scaler is downstream of motion acquisition. The two original
trajectories and all intervention times must match before interpreting results.
"""
import argparse
from . import trial as t,check

def verify_source(s):
    i=s.index('static int update(')
    j=s.index('static int core_v2(')
    h=s[j:s.index('/* Offline leg feedback coefficients',j)]
    refs=[l.strip() for l in s[i:j].splitlines() if 'k[2]' in l and 'negative' not in l]
    assert not refs and 'double speed=fabs(k[2]);' in h and 'int reorient=(k[2]<0.);' in h
    assert h.count('k[2]')==2 and 'v[48]=bound(o[48]*(1.-amount),.055,o[48]);' in h
    assert 'if(!update(a,o,pred))return APPLIED;' in h

def exercise(name,prefixes,actor,workers):
    keys={False:{},True:{}}
    program=None
    for prefix in prefixes:
        for suite in ('main','stresses','forward'):
            path=t.ROOT/'v2/evidence'/(prefix+'_'+suite)
            d,g,_=check.read(path)
            check.require(d['stage']=='development' and actor in d['variants'],'specified dev actor')
            source=(path/'source.c').read_text('utf8')
            k=d['variants'][actor]
            if program is None:program=(source,k)
            check.require(program==(source,k) and k[2]<0,'same program with steering on')
            for key,r in g.items():
                a,b=r['code'],r[actor]
                if b['trigger'] or a['trajectory']!=b['trajectory']:
                    chosen=keys[d['extended']]
                    assert key not in chosen
                    chosen[key]=[a['trajectory'],b['trajectory']]
    source,k=program
    verify_source(source)
    cfg={'code':None,actor:k}
    for label,degree in [('no_scale',1e-30),('mild',.34),('strong',.86)]:
        v=list(k)
        v[2]=-degree
        cfg[label]=v
    assert 1.-abs(cfg['no_scale'][2])==1.
    for ext,selected in keys.items():
        path=t.begin(name+('_extra' if ext else '_main'),sorted(selected),cfg,source,workers,None,ext,
              args=['v2.stride',name,actor,*prefixes,'--workers',workers])
        _,g,_=check.read(path)
        for key,r in g.items():
            check.require([r[v]['trajectory'] for v in ['code',actor]]==selected[key],'changed original traces')
            check.require(len(set(r[v]['first_trigger'] for v in cfg if v!='code'))==1,'pre-trigger effect')
        print(path.name,'paired',len(g),flush=True)
        for name1 in list(cfg)[1:]:
            a=check.audit(g,name1)
            print(name1,dict(a['counts']),flush=True)

if __name__=='__main__':
    p=argparse.ArgumentParser()
    p.add_argument('name')
    p.add_argument('actor')
    p.add_argument('prefixes',nargs='+')
    p.add_argument('--workers',type=int,default=3)
    args=p.parse_args()
    exercise(args.name,args.prefixes,args.actor,args.workers)
