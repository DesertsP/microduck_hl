"""Coverage and failure audit. Never omit a failed machine from the primary result."""
from .totals import *
from .verify import records
def run():
    groups=defaultdict(lambda:defaultdict(list))
    archive=defaultdict(list)
    nominal={}
    prefixes={}
    for i in range(6):
        for c,g in records(RESULT/('full'+str(i))):
            if c[1] not in TASKS[1:-1]:continue
            b,r=g['full_test'],g['full_execution']
            seed=c[0]
            if not c[-1]:
                nominal[seed]=b
                continue
            speed=abs(b['pre']['speed']-r['pre']['speed'])
            moving=min(r['pre']['gain'],b['pre']['gain'])>=.4
            matched=moving and speed<=(.20 if c[1].startswith('turn') else .04)
            same=matched and b['phase']==r['phase']
            for label,ok in [('all',True),('moving',moving),('speed',matched),('support',same)]:
                if ok:
                    row=(seed,b['fall'],r['fall'])
                    for task in ['all',c[1]]:
                        groups[label,task]['all'].append(row)
                        groups[label,task]['weak' if c[-1]<=.24 else 'strong'].append(row)
            key=seed,c[5]
            assert prefixes.setdefault(key,(b['prefix'],r['prefix']))==(b['prefix'],r['prefix'])
            archive[key].append((c,b,r))
    out=[]
    for (label,task),v in groups.items():
        for category,g in v.items():
            out.append(dict(filter=label,task=task,strength=category,n=len(g),machines=len(set(x[0] for x in g)),
                   candidate=sum(x[1] for x in g),rl=sum(x[2] for x in g)))
    writecsv(DIR/'results/coverage.csv',out)
    examples=[]
    for (seed,wave),z in archive.items():
        assert [c[-1] for c,b,r in z]==LEVELS
        for i,(c,b,r) in enumerate(z[:2]):
            if not b['fall']:continue
            h=next(((d[-1],v) for d,v,_ in z[i+1:] if not v['fall']),None)
            def gap(r):
                u=r['transitions']
                return (u[2]-u[1])*20 if len(u)>2 else None
            examples.append(dict(seed=seed,wave=wave,Ns=c[-1],task=c[1],nominal_fell=nominal[seed]['fall'],
                 gain=b['pre']['gain'],rl_gain=r['pre']['gain'],yaw=b['pre']['actual'][2],at50=b['at']*.02,at5=b['at5']*.005,
                 gap=gap(b),calm=b['calm']>=0,slip300_600=b['windows'][2]['slip'],rate600_1100=b['windows'][3]['rate'],
                 stronger=h[0] if h else None,passed=h[1]['success'] if h else None,gap2=gap(h[1]) if h else None))
    writecsv(DIR/'results/weak-pairs.csv',examples)
    print('failures',len(examples),'independent',len(set(d['seed'] for d in examples)))
if __name__=='__main__':run()
