"""Post-freeze diagnostic. Check right-censoring at 7 s without changing scores.
Replay all 9072 exact prefixes for all three actors, then hold zero command 3 s longer.
"""
from .statistics import *
from .finalsuite import restore,now
def setup(src):
    global lab
    lab=Lab(True,walk=False,source=src)
def extend(item):
    c,r=item
    out={}
    for name in ['base','test','execution']:
        b=r['full_'+name]
        y,z,aux,s,x,seg,off=lab.simulate(c,name,length=500)
        assert sha(y[:350].tobytes())==b['hash']
        assert not x[350:,:10].any()
        stop=first(((z[:,:,9]<.07)|(z[:,:,10]<2**-.5)).any(1)|(y[:,15].astype(int)&2>0))
        assert bool(0<=stop<350)==b['fall']
        tilt=angles(y)[0]
        settled=bool((tilt[-25:]<8).all() and (np.linalg.norm(y[-25:,16:19],axis=-1)<3.5).all())
        out[name]=dict(fall=stop>=0,at=stop,late=stop>=350,settled=settled,slip=round(sliding(y)*1000,3),
            hash=sha(y.tobytes()),prefix=b['hash'],refusal=first(y[:,15].astype(int)&16))
    return c,out
def execute_extension(original='blind',output='extended'):
    src=restore()
    folder=OUT/output;folder.mkdir(exist_ok=False)
    rows=combined(original)
    (folder/'design.json').write_text(dump(dict(source=sha(src.encode()),start=now(),cases=len(rows),length=500,method='all three actors, exact prefix plus 3 s rest')))
    t=time.time();results=[]
    with ProcessPoolExecutor(8,initializer=setup,initargs=(src,)) as p,gzip.open(folder/'pairs.jsonl.gz','xb',compresslevel=3) as f:
        for i,result in enumerate(p.map(extend,rows,chunksize=3)):
            results.append(result)
            f.write((dump(result)+'\n').encode())
            if i%1000==999:print('10s check',i+1,round(time.time()-t),flush=True)
    summary={}
    for k in ['base','test','execution']:
        summary[k]=dict(fall=sum(r[k]['fall'] for c,r in results),late=sum(r[k]['late'] for c,r in results),
          stable=sum(r[k]['settled'] and not r[k]['fall'] for c,r in results),
          rescued=sum(r['base']['fall'] and not r[k]['fall'] for c,r in results),
          new=sum(not r['base']['fall'] and r[k]['fall'] for c,r in results))
    meta=dict(episodes=len(results)*3,summary=summary,sha256=sha((folder/'pairs.jsonl.gz').read_bytes()),end=now())
    (folder/'end.json').write_text(dump(meta));print(meta)
if __name__=='__main__':execute_extension(*sys.argv[1:])
