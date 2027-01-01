"""Check common prelude and report direction, tradeoffs and residuals."""
from .score3 import verify,Counter,effect
def audit(label,arm):
    rows=verify(label)
    missing=0
    for k,g in rows:
        n=g['ONNX']
        if 'prepare_hash' in n:assert n['prepare_hash']==g['stock']['prepare_hash']
        else:missing+=1
    print(label,'missing ONNX prepare_hash',missing)
    if label=='confirm5':assert missing==0
    for floor in ['wood','mat']:
        data=[g for k,g in rows if k[4]==floor]
        for n in ('ONNX','stock','parent',arm):
            c=Counter()
            for g in data:
                r=g[n];a=g['parent']
                c.update(N=1,fall=r['fall'],done=effect(r),back=r['fall'] and r['fall_pitch']<0,
                    saved=a['fall'] and not r['fall'],new=r['fall'] and not a['fall'],
                    hard=bool(r['hard']),lost=effect(a) and not effect(r))
            print(floor,n,*c.values())
    print('hard',Counter(tuple(g[arm]['hard']) for k,g in rows))
    print('vs ONNX residuals',Counter((k[4],k[3],('back' if g[arm]['fall_pitch']<0 else 'front')) for k,g in rows if g[arm]['fall'] and not g['ONNX']['fall']))
if __name__=='__main__':
    audit('dev5','m1-1')
    audit('confirm5','candidate')
