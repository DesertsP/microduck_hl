"""Read a complete paired development batch. No intermediate peeking at holdout."""
import json,gzip,sys,hashlib
from pathlib import Path
ROOT=Path(__file__).resolve().parent.parent/'local/brake'
def read(tag):
    d=ROOT/tag
    m=json.loads((d/'end.json').read_bytes())
    p=d/'stats.gz'
    assert m['sha']==hashlib.sha256(p.read_bytes()).hexdigest()
    rows=list(map(json.loads,gzip.open(p)))
    assert len(rows)==m['n']
    return rows
def part(k):
    if len(k)==7:return 'reg' if k[3]=='base' and k[5]!='grid' else 'stress'
    return 'front' if k[8]>0 else 'rear'
def summarize(rows):
    bins=[[g for k,g in rows if part(k)==a]for a in ['front','rear','reg','stress']]
    print('name front rear reg stress  falls done new wood_new lost hard_new')
    print('n',*[len(x)for x in bins])
    for name in rows[0][1]:
        fresh=lambda g:g[name]['fall'] and not g['student']['fall']
        print(name,*[sum(g[name]['fall'] for g in a) for a in bins],
            sum(g[name]['fall'] for k,g in rows),sum(g[name]['done']for k,g in rows),
            sum(fresh(g)for k,g in rows),sum(fresh(g)for k,g in rows if k[4]=='wood'),
            sum(g['student']['done']and not g[name]['done']for k,g in rows),
            sum(bool(g[name]['hard'])and not g['student']['hard']for k,g in rows))
if __name__=='__main__':
    for tag in sys.argv[1:]:summarize(read(tag))
