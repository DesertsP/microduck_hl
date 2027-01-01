"""Common-handoff push panel. Clock is relative to the rise request."""
from . import arena as A
from .arena import *
def combined():
    return (HERE/'moment.c').read_text().replace('static int student(','static int inner(')+'\n'+(HERE/'balance.c').read_text()
def panel(start,n):
    for j in range(n):
        for t in [26,42,60,103,158,195]:
            for sign in [-1,1]:
                seed=start+j
                yield (seed,16 if j%2 else 39,False,'base',['wood','mat','patch','wood'][j%4],
                    [0,'q12',0,'near'][(j//2)%4],False,t,sign*[.14,.20,.24,.28][(j+t//10)%4])
def init(ext,variants):
    A.init(ext,variants)
    global push
    push=None
    for attr in ['session','raw']:
        original=getattr(A,attr)
        def wrapped(act,x,p,orig=original):
            if push:
                i,amount=push
                x[i:i+5,7]=amount/.1
            return orig(act,x,p)
        setattr(A,attr,wrapped)
def run(job):
    global push
    key,names=job
    push=(150+key[1]+key[7],key[8])
    k=key[:7]
    g={n:A.run(k,n) for n in names}
    assert len(set(v['prefix'] for v in g.values()))==1
    return key,g
def test(tag,keys,ext,variants,workers):
    keys=list(keys)
    names=BASES+list(variants)
    dest=TMP/tag;dest.mkdir(exist_ok=False)
    (dest/'plan.json').write_text(json.dumps(dict(arms=variants,keys=keys,controller=sha(source()),ext=sha(ext),model=MODEL,scale=1,filter=[.5,.7])))
    (dest/'student.c').write_bytes(ext.encode())
    start=time.time()
    with ProcessPoolExecutor(workers,initializer=init,initargs=(ext,variants)) as pool,gzip.open(dest/'stats.gz','xt') as f:
        for i,row in enumerate(pool.map(run,((k,names) for k in keys)),1):
            f.write(json.dumps(row)+'\n')
    (dest/'end.json').write_text(json.dumps(dict(n=i,sha=fingerprint(dest/'stats.gz'),seconds=time.time()-start)))
def knobs():
    opts={}
    for j in [0,1,2,3]:
        for onset,th in [(22,.09),(32,.12),(45,.075)]:
            k=[th,th+.02,.045,onset,.045,-.015,.45,75,12.,1.05,.34,0.,1.,0.,.39]
            if j==1:k[9:11]=[1.,.10]
            if j==2:k[13]=.8
            if j==3:k[0]=1.
            opts[str(j)+'_'+str(onset)]=([0.]*40+k,None)
    return opts
if __name__=='__main__':test('capture01',panel(12120000,36),combined(),knobs(),5)
