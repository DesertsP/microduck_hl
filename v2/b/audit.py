"""False-intervention audit on disclosed, disjoint development conditions only.
Input is the immutable cohort list in a paired report. The controller has no
access to any stratification variable, score or original rollout.
"""
from .paired import rows_of,HERE,key,digest,create
from . import paired
from v2 import check
from collections import defaultdict,Counter
import json,sys,struct
import numpy as np

def classes(r):
    t=r['tilt']
    band='<6' if t<6 else '6-8' if t<8 else '8-10' if t<10 else '>=10'
    delay=str(r['lag'])+'+'+str(r['imu'])
    yield 'all'
    yield 'timing/'+delay
    yield 'task/'+r['task']
    yield 'ground/'+r['kind']
    yield 'ground-task/'+r['kind']+'/'+r['task']
    yield 'load/'+r['stress']
    yield 'timing-tilt/'+delay+'/'+band
    yield 'tilt/'+band
    if r['kind']=='mat':yield 'mat/'+delay
    if r['success']:
        yield 'passed'
        yield 'passed-tilt/'+band
        if t<8:yield 'passed<8'
        if r['lag']<=20 and r['imu']==0:
            yield 'passed-fast'
            if t<8:yield 'passed-fast<8'

def run(name):
    root=HERE/'evidence'
    path=root/(name+'.json')
    manifest=json.loads(path.read_bytes())
    actor=manifest['actor']
    groups=defaultdict(Counter)
    er=defaultdict(Counter)
    exceptions=[]
    tails=defaultdict(lambda:defaultdict(list))
    used=set()
    for label,info in manifest['cohorts'].items():
        d,base,rr=rows_of(label)
        rows={key(r):r for r in rr if r['actor']==actor}
        assert digest(struct.pack('<12d',*d['variants'][actor]))==manifest['knobs_hash']
        assert d['source']==manifest['source'] and d['baseline_hash']==info['baseline_sha256']
        assert set(rows)<=set(base) and len(rows)==info['simulated'] and len(base)==info['n']
        assert not used.intersection(base)
        used.update(base)
        for case,x in base.items():
            y=rows.get(case,x)
            m=check.pair(x,y)
            if m['lost']:
                exceptions.append(dict(case=case,lag=x['lag'],imu=x['imu'],start=y['first_trigger'],errors=y['errors'],
                   tilt=[x['tilt'],y['tilt']],stop=[x['stop_mm'],y['stop_mm']],slip=[x['slip_mm'],y['slip_mm']]))
            small={k:m[k] for k in ('n','base_pass','on_success','active','lost','gained','base_fall','rescued','full_rescue','new_fall','new_hard','protected','base_cross','cross')}
            for g in classes(x):
                groups[g].update(small)
                if m['lost']:er[g].update(y['errors'])
                if m['on_success'] and ('/' not in g or g.startswith('timing/')):
                    for f in ('slip_mm','stop_mm','tilt','vx_err','vy_err','turn_err','power_proxy','jump'):
                        a,b=x.get(f),y.get(f)
                        if a is not None and b is not None:tails[g][f].append([a,b,b-a])
    assert all(manifest['overall']['totals'][k]==v for k,v in groups['all'].items())
    quant={g:{f:np.percentile(vals,[50,95,100],axis=0).round(5).tolist() for f,vals in data.items()} for g,data in tails.items()}
    out=dict(parent=name,sha256=digest(path.read_bytes()),actor=actor,counters=dict(sorted(groups.items())),
             loss_reasons=er,on_success_p50_p95_max_base_new_pairedDelta=quant,exceptions=exceptions)
    create(root/(name+'-audit.json'),(json.dumps(out,ensure_ascii=False,allow_nan=False,sort_keys=True,indent=1)+'\n').encode())
    print(name, 'n original_pass active_on_pass lost gain falls rescued complete_rescue new_hard')
    for g,s in sorted(groups.items()):
        if '/' not in g or g.startswith(('timing/','mat/')) or (g.startswith('ground-task/') and s['lost']>s['gained']):
            print(g,*(s[k] for k in ('n','base_pass','on_success','lost','gained','base_fall','rescued','full_rescue','new_hard')),dict(er[g]))
    print('p95 delta on active original pass', {k:v[1][2] for k,v in quant.get('all',{}).items()})
if __name__=='__main__':
    for label in sys.argv[1:]:run(label)
