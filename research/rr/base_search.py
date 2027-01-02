from rr.front import *
from collections import Counter
if __name__=='__main__':
    from rr.model import items,sign,fit,end
    grid=[]
    rng=np.random.default_rng(384)
    for direction in (-1,1):
        for j in (18,22,26,30):
            cases=[items[i][0] for i in np.flatnonzero((sign==direction)&(end<100))][::3]
            for n in (5,11,19):
                for v in rng.uniform(-.25,.25,(10,3)):
                    k=[*v,n,j]
                    grid.extend((k,c) for c in cases)
    with ProcessPoolExecutor(10,initializer=init) as p,open('runs/early.jsonl','x') as out:
        for item,res in zip(grid,p.map(job,grid,chunksize=6),strict=True):
            print(json.dumps([*item,*res]),file=out)
