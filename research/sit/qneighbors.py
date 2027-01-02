from .qcase import *
from collections import Counter
if __name__=='__main__':
    frozen=sys.argv[1]=='candidate'
    lock=json.loads((HERE/'qlock.json').read_bytes()) if frozen else {}
    lib=controller(lock.get('source','dual.c'))
    cfg=json.loads((HERE/'qdev/plan.json').read_bytes())['params']
    if frozen:cfg={"stock":[0]*6,"candidate":lock["params"]}
    for label,k in cfg.items():
        z=dict(suite(lib,k,label=='stock'))
        print(label,{i:v for i,v in z.items() if i in ['grid','near','stock-166','new-166','new60']},
              [name for name,v in z.items() if name[:3] in ('dif','zer','nat') and not v[0] and not v[2] and v[3]<8],flush=True)
    ref=np.load(r.DIR/'near.npz')
    for label in ['stock',sys.argv[1]]:
        k=cfg[label]
        outcomes=[]
        for row in json.loads((r.DIR/'extra.json').read_bytes())['near']:
            par=dict(r.pars['new'],lag=row['lag'],res=row['res'])
            v=run(lib,k,-166,par,imu=1,fr=row['fr'],ref=ref[str(len(outcomes))] if label=='stock' else None)
            outcomes.append(v)
        if label=='stock':base=outcomes
        print(label,Counter((a is not None,b is not None,f is not None,t<8) for a,b,f,t in outcomes),
            'saved',sum(a[0]!=None and b[0]==None for a,b in zip(base,outcomes)),
            'new',sum(a[0]==None and b[0]!=None for a,b in zip(base,outcomes)))
