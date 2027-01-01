"""Offline supplemental loaded boundary audit and short impact windows."""
from .statistics import *
from .finalsuite import restore
ACTORS=('full_base','full_test','full_execution')
def setup(src):
    global lab
    lab=Lab(True,walk=False,source=src)
def check(item):
    c,r=item
    out={}
    for k in ACTORS:
        b=r[k]
        y,z,aux,s,x,seg,off=lab.simulate(c,k[5:])
        assert sha(y.tobytes())==b['hash']
        end=b['at5']//4 if b['at5']>=0 else len(y)
        load=y[:end,7:9]>.2
        soft=aux[:end,:2]>.5
        i=first((soft&load).any(1))
        j=first((~soft&load).any(1))
        both=min(i,j)>=0
        ordered=both and ((i>j) if c[2]=='enter' else (j>i))
        f=z.reshape(-1,16)[:,:4]
        assert np.array_equal(f.max(0).round(4),b['peaks'])
        t=[first(v>.2) for v in f.T]
        short=[round(float(f[h:h+20,p].sum()*.005),6) if h>=0 else 0. for p,h in enumerate(t)]
        out[k]=dict(soft=i,hard=j,both=both,ordered=ordered,touch=t,short=short,
            head_first=t[0]>=0 and t[0]==min(v for v in t if v>=0))
    return c,out
def main(name):
    src=restore()
    rows=combined(name)
    use=[(c,r) for c,r in rows if c[-1] and (c[2] in ['enter','exit'] or
        (r['full_base']['fall'] and r['full_test']['fall']))]
    dst=OUT/name
    a=[]
    with ProcessPoolExecutor(9,initializer=setup,initargs=(src,)) as pool,gzip.open(dst/'loading.jsonl.gz','xb') as f:
        for i,data in enumerate(pool.map(check,use,chunksize=4)):
            a.append(data)
            f.write((dump(data)+'\n').encode())
            if i%1000==999:print(i+1,flush=True)
    report={}
    for mode in ['enter','exit']:
        v=[r for c,r in a if c[2]==mode]
        report[mode]=dict(n=len(v),actors={k:[sum(r[k][j] for r in v) for j in ('both','ordered')] for k in ACTORS},
           shared=sum(all(r[k]['ordered'] for k in ACTORS) for r in v))
    v=[r for (c,r),(d,m) in zip(a,use) if m['full_base']['fall'] and m['full_test']['fall']]
    report['common']=dict(n=len(v),actors={k:dict(first=sum(r[k]['head_first'] for r in v),
            impulse=quant([r[k]['short'] for r in v])) for k in ACTORS})
    (dst/'loading.json').write_text(dump(report))
    print(report)
if __name__=='__main__':main(sys.argv[1])
