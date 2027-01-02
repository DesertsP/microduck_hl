"""Archive development summaries, with immutable controller and raw trial hashes."""
from .totals import writecsv
from .by_task import summarize
from .study import *
def archive(groups=('audit','stage','light','confirm')):
    out=[]
    for group in groups:
        folder=STORE/group
        paths=sorted(f for f in folder.iterdir() if f.name!='control' and (f/'end.json').exists())
        c=json.loads((folder/'control/design.json').read_bytes())['cases']
        counts=[sum(a[1] in TASKS[1:-1] and a[-1]==j for a in c) for j in LEVELS]
        for path in [folder/'control']+paths:
            spec=json.loads((path/'design.json').read_bytes())
            assert c==spec['cases']
            table=summarize(group,path.name)
            for label,summary in table.items():
                rows=list(summary.values())
                z=np.sum([a['falls'] for a in rows],0).astype(int)
                if label=='execution':target=z
                v=dict(group=group,actor=label,n=sum(a['n'] for a in rows),
                    fell=int(z.sum()),passed=sum(a['passed'] for a in rows),limit=sum(a['limit'] for a in rows),
                    n0=sum(a['clean'] for a in rows),fell0=sum(a['zero'] for a in rows),pass0=sum(a['held'] for a in rows))
                for j,level in enumerate(LEVELS):
                    v[f'n{level:.2f}']=counts[j]
                    v[f'fall{level:.2f}']=int(z[j])
                v['controller']=spec.get('source',spec.get('controller'))
                v['pairs_sha256']=json.loads((path/'end.json').read_bytes())['sha256']
                out.append(v)
            if path.name=='control':assert 'execution' in table and 'base' in table
        for a in out:
            if a['group']!=group:continue
            d=[a[f'fall{level:.2f}']-int(target[i]) for i,level in enumerate(LEVELS) if counts[i]]
            a['met']=sum(x<=0 for x in d)
            a['positive']=sum(max(x,0) for x in d)
    writecsv(DIR/'development.csv',out)
    for row in out:
        if row['actor'] in ('base','execution','a31','b40','c40','i61','rapid24') or row['actor'].startswith('arc'):
            print(*(row[k] for k in ['group','actor','n','fell','passed','met','positive','fell0','pass0']))
if __name__=='__main__':archive()
