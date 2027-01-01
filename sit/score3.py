from .north import *
import numpy as np
def verify(f):
    p,rows=read(f)
    names=['nndev','nnconfirm'] if f in ('combined','tight3','fuse','pilot3') else ['nnextra' if f=='mass6' else 'nn'+f]
    if f in ('stop7','dev5'):names=['nndev','nnconfirm','nnextra']
    lookup={}
    for name in names:
        h,data=nn(name)
        assert h['walk_parent']==p['walk_parent']=='unified'
        lookup.update({tuple(k):v for k,v in data})
    assert len(rows)==len(lookup)
    for k,g in rows:
        assert tuple(k) in lookup
        assert len(set(v['prepare_hash'] for v in g.values()))==1
        assert len(set(v['start_hash'] for v in g.values()))==1
        g['ONNX']=lookup[tuple(k)]
    return rows
def show(f):
    rows=verify(f)
    print('n fall done saved new lost limit refusal posterior')
    for label in ['all','wood','mat','near','grid','q12']:
        for name in rows[0][1]:
            c=Counter()
            for k,g in rows:
                if label!='all' and label not in k[4:6]:continue
                r=g[name];a=g['parent']
                c.update(n=1,falls=r['fall'],complete=effect(r),saved=a['fall'] and not r['fall'],
                    new=r['fall'] and not a['fall'],lost=effect(a) and not effect(r),
                    limit='limit' in r['hard'],refusal=r['refused'],back=r['fall'] and r['fall_pitch']<0)
            print(label,name,*c.values())
    if 'candidate' in rows[0][1]:
        lock=json.loads((root/(f+'.json')).read_bytes())
        assert hashlib.sha256((root/f/'assist.c').read_text().encode()).hexdigest()==lock['sha']
        assert json.loads((root/f/'plan.json').read_bytes())['params']['candidate']==lock['params']
        ids={k[0] for k,g in rows}
        assert ids==set(range(lock['start'],lock['start']+lock['n']))
        assert len(rows)==len(ids)*28
        for plan in root.glob('*/plan.json'):
            if plan.parent.name not in (f,'nn'+f):
                assert not ids.intersection(k[0] for k in json.loads(plan.read_bytes())['keys'])
        for ref in ['stock','parent','ONNX']+(['V3'] if f=='confirm4' else []):
            z=np.zeros((len(ids),2))
            pairs=Counter()
            for k,g in rows:
                r=g['candidate'];a=g[ref]
                pairs.update(saved=a['fall'] and not r['fall'],new=r['fall'] and not a['fall'],
                             lost=effect(a) and not effect(r),gain=effect(r) and not effect(a))
                z[k[0]-lock['start']]+=[r['fall']-a['fall'],int(effect(r))-int(effect(a))]
            sim=np.random.default_rng(386).integers(len(ids),size=(20000,len(ids)))
            print(ref,pairs,np.percentile(z[sim].mean(axis=1)*100/28,[2.5,97.5],axis=0).round(2))
        for k,g in rows:
            if g['candidate']['fall'] and not g['parent']['fall']:print('new',k,g['candidate']['fall_tick'],g['candidate']['fall_pitch'])
if __name__=='__main__':show(sys.argv[1])
