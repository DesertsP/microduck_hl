"""Read-only check of stored evidence. Python standard library, no model or simulator."""
import json,hashlib,gzip,sys
from pathlib import Path
from collections import Counter

root=Path(__file__).resolve().parent
folder=root/'evidence'
def load(p):
    return json.loads(p.read_bytes())
def digest(p):
    return hashlib.sha256(p.read_bytes()).hexdigest()
def lines(name):
    path=folder/name
    data=path/'pairs.jsonl.gz'
    assert digest(data)==load(path/'end.json')['sha256'],name
    with gzip.open(data,'rb') as f:
        yield from map(json.loads,f)

def check(name):
    if not __debug__:raise RuntimeError('Run without -O')
    record=folder/name
    lock=load(root/'frozen/lock.json')
    assert digest(root/'frozen/impulse.c')==lock['controller']
    assert all(hashlib.sha256((root/k).read_bytes().replace(b'\r\n',b'\n')).hexdigest()==v for k,v in lock['scripts'].items())
    assert load(record/'design.json')['source']==lock['controller']
    for suffix in ['','_rl','_q09']:
        cfg=load(folder/(name+suffix)/'design.json')
        assert cfg['engine']==lock['engine'] and cfg['parent']==lock['parent']
    summary=load(record/'summary.json')
    unique=set()
    stats=Counter()
    new=set()
    for (c,r),(cc,rl) in zip(lines(name),lines(name+'_rl'),strict=True):
        assert c==cc and tuple(c) not in unique
        unique.add(tuple(c))
        r.update(rl)
        for group in ['all','pushed' if c[-1] else 'clean']:
            for k in ('full_base','full_test','full_execution'):
                a=r[k]
                for metric,raw in [('n',1),('fall',a['fall']),('pass_count',not(a['hard'] or a['errors'])),
                      ('slide','slide' in a['hard']),('limit','limit' in a['hard']),('touch',a['first_head']>=0)]:
                    stats[group,k,metric]+=raw
        for mode in ['walk','full']:
            a,b=r[mode+'_base'],r[mode+'_test']
            if b['fall'] and not a['fall']:
                stats[mode,'new']+=1
                if mode=='walk':new.add(tuple(c))
            stats[mode,'saved']+=a['fall'] and not b['fall']
            stats[mode,'lost_pass']+=a['success'] and not b['success']
    assert len(unique)==9072 and len({c[0] for c in unique})==1296
    for key,v in stats.items():
        if len(key)==3:
            group,actor,metric=key
            assert summary[group]['absolute'][actor][metric]==v,key
    for mode,group in [('walk','walk'),('full','all')]:
        pair=summary[group]['contrasts'][mode+'_base__'+mode+'_test']
        for k in ('saved','new','lost_pass'):assert pair[k]==stats[mode,k]
        print(mode,'saved / new / lost_pass',pair['saved'],pair['new'],pair['lost_pass'])
    tails=load(record/'tails.json')
    assert {tuple(x['case']) for x in tails if not x['base']['fall'] and x['test']['fall']}==new
    print('parent fell in held replay',sum(tuple(x['case']) in new and x['base']['continued']>=0 for x in tails))
    for tag,info in load(record/'traces/index.json').items():
        assert digest(record/'traces'/(tag+'.npz'))==info['sha256']
    for suffix,n in [('_q09',3024),('_task',432),('_reg',2448)]:
        assert sum(1 for _ in lines(name+suffix))==n
    task=load(folder/(name+'_task')/'summary.json')['all']
    trials=[r['test'] for c,k,f,r in lines(name+'_task')]
    for key,metric in [('begin','started'),('up','rose'),('walk','resumed'),('relapse','relapse')]:
        assert sum(t[key]>=0 for t in trials)==task['test'][metric]
    cases=load(folder/(name+'_fault')/'result.json')
    assert len(cases)==248 and sum(v['passed'] for c,v in cases)==load(folder/(name+'_fault')/'end.json')['passed']
    print('verified',len(unique),'matched cases;',len(trials),'service cases;',len(cases),'faults')
    print('evidence integrity OK; zero-new-fall gate', 'FAILED' if any(stats[m,'new'] for m in ('walk','full')) else 'clear')
if __name__=='__main__':check(sys.argv[1] if len(sys.argv)>1 else 'blind')
