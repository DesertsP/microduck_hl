"""Post-freeze matched no-force diagnostics. Never feed the results to a controller."""
from .statistics import *
from .finalsuite import restore
actors=['base','test','execution']
bins=[(0,5),(5,15),(15,30),(30,45)]
def init_compare(src):
    global lab
    lab=Lab(True,walk=False,source=src)
def compare(block):
    assert len(block)==7 and block[-1][0][-1]==0
    out=[{} for _ in block[:-1]]
    for actor in actors:
        name='full_'+actor
        c0,r0=block[-1]
        v,w,*_=lab.simulate(c0,actor)
        assert sha(v.tobytes())==r0[name]['hash']
        for i,(c,r) in enumerate(block[:-1]):
            assert c[:-1]==c0[:-1]
            h=c[3]
            y,z,*_=lab.simulate(c,actor)
            assert sha(y.tobytes())==r[name]['hash'] and np.array_equal(y[:h],v[:h])
            delta=np.abs(y[h:h+45,78:92]-v[h:h+45,78:92])
            feet=1000*(z[h:h+45,-1,12:16]-w[h:h+45,-1,12:16]).reshape(45,2,2)
            gyro=np.linalg.norm(y[h:h+45,16:18],axis=1)
            dv=np.linalg.norm(y[h:h+45,16:18]-v[h:h+45,16:18],axis=1)
            t=r[name]['at5'];s=r0[name]['at5']
            end=min([350]+[n//4 for n in (s,t) if n>=0])-h
            out[i][actor]=dict(valid=end,signals=[
               [round(float(gyro[a:b].max()),4),round(float(np.linalg.norm(feet[a:b],axis=2).max()),3),
                round(float(delta[a:b,[2,3,11,12]].max()),4),round(float(delta[a:b,5:9].max()),4),round(float(dv[a:b].max()),4)]
               for a,b in bins])
    return out
def main(name):
    rows=combined(name)
    src=restore()
    path=OUT/name
    groups=defaultdict(list)
    with ProcessPoolExecutor(8,initializer=init_compare,initargs=(src,)) as pool,gzip.open(path/'phase_metrics.jsonl.gz','xb') as f:
        blocks=[rows[i:i+7] for i in range(0,len(rows),7)]
        for n,data in enumerate(pool.map(compare,blocks,chunksize=1)):
            for (c,r),vals in zip(blocks[n][:-1],data,strict=True):
                f.write((dump([c,vals])+'\n').encode())
                groups['all'].append(vals)
                if c[1] in ('stop','stand'):continue
                groups['motion'].append(vals)
                b,t,l=[r['full_'+k] for k in actors]
                if t['fall'] and not l['fall']:
                    groups['RL_strict' if l['success'] else 'RL_hard' if l['hard'] else 'RL_balance'].append(vals)
                if l['fall'] and not t['fall']:groups['reverse'].append(vals)
                if b['fall'] and not t['fall']:groups['saved'].append(vals)
            if n%200==199:print(n+1,flush=True)
    summary={}
    for k,g in groups.items():
        result=[]
        for i,(start,end) in enumerate(bins):
            v=[z for z in g if min(r['valid'] for r in z.values())>=end]
            result.append(dict(end_ms=20*end,n=len(v),actors={a:quant([z[a]['signals'][i] for z in v]) for a in actors}))
        summary[k]=dict(n=len(g),windows=result)
    (path/'phase_metrics.json').write_text(dump(summary))
    print([(k,g['n']) for k,g in summary.items()])
if __name__=='__main__':main(sys.argv[1])
