from .score3 import *
def summarize():
    base={}
    for f in ('mass4','mass5','mass6','confirm4'):
        q,rows=read(f)
        if f=='mass6':
            ids=['nnextra']
        elif f=='confirm4':
            ids=['nnconfirm4']
        else:
            ids=['nndev','nnconfirm']
        keys={}
        for name in ids:
            meta,data=nn(name)
            assert meta['walk_parent']==q['walk_parent']=='unified'
            assert meta['model']['sha256']=='1c94934c6421ec72ed48079cea74966868a7a59f7d732e0207d0f7bdaeed3c50'
            keys.update({tuple(k):v for k,v in data})
        for k,g in rows:
            assert tuple(k) in keys
            for name in ['stock','parent','V3']:
                if name in g:
                    assert base.setdefault((tuple(k),name),g[name]['trajectory'])==g[name]['trajectory']
            assert len({v['start_hash'] for v in g.values()})==1
    for name in ('combined','extra','damp','tight3'):
        for k,g in read(name)[1]:
            for label in ('stock','parent','hybrid'):
                t=(tuple(k),'V3' if label=='hybrid' else label)
                if label in g and t in base:assert g[label]['trajectory']==base[t]
    rows=verify('confirm4')
    for side in ('parent','V3','candidate'):
        print(side,'exclusive falls grouped by direction, surface, teacher completion')
        print(Counter((('pre' if g[side]['fall_tick']<0 else 'back' if g[side]['fall_pitch']<0 else 'front'),k[4],effect(g['ONNX'])) for k,g in rows if g[side]['fall'] and not g['ONNX']['fall']))
    for ref in ('stock','parent','V3'):
        for floor in ('wood','mat'):
            print(ref,floor,Counter((bool(g[ref]['fall']),bool(g['candidate']['fall'])) for k,g in rows if k[4]==floor))
if __name__=='__main__':summarize()
