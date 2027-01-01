from rr.front import *
from collections import Counter
if __name__=='__main__':
    from rr.model import items,sign,fit,end
    grid=[]
    for j in (18,20,22,24,26):
        cases=[items[i][0] for i in np.flatnonzero(sign==-1)]
        for g in [(.17,.032,-.115,5),(.025,-.144,-.104,11),(.2,-.115,-.087,11),(.204,.027,-.16,11),(.23,0,-.2,9),(.18,0,-.12,7)]:
            grid.extend(([*g,j],c) for c in cases)
    with ProcessPoolExecutor(10,initializer=init) as p,open('runs/backpulse.jsonl','x') as out:
        for item,res in zip(grid,p.map(job,grid,chunksize=4),strict=True):
            print(json.dumps([*item,*res]),file=out)
