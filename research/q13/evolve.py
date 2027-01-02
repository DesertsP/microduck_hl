"""Paired development search. Saved parents include exact teacher and joint controls."""
from . import arena as A
from .arena import *
seq=[0.]*20
starting=[[18,6,1.5,.6,10,54,.09,-.02,.02,-.045,-.12,0,.05,-.09,-.18,12,.84,.22,0,0],
          [20,14,1.2,0,9,21,.10,-.10,.12,.1,-.09,-.21,.11,.27,-.23,6,.85,.4,0,0]]
lo=np.array([14,1,-2,-4,2,5,.025,-.24,-.22,-.36,-.36,-.28,-.24,-.36,-.42,1,.1,0.,-50,0])
hi=np.array([34,19,5,5,24,100,.17,.24,.25,.38,.38,.28,.24,.44,.42,32,.99,1.,50,0])
sd=np.array([3,2,1.6,1.5,4,15,.035,.055,.062,.082,.08,.07,.08,.1,.09,5,.17,.26,15,0])
def simulate(job):
    k,a=job
    out=[]
    for p in a:
        A.bank['s']=(np.asarray(p,float),np.zeros(1))
        v=A.run(k,'s')
        out.append([int(v['fall']),int(v['done']),int(v['refused']),int('limit' in v['hard']),v['hash'][:12]])
    return out

def pool_select(data,bank,keys,rng,quota):
    neg=[i for i,(k,g) in enumerate(data) if g['joint']['fall'] and (g['joint']['tick'] or -1)>0 and
        int(g['joint']['pitch']<0)==bank and i in keys]
    good=[i for i in keys if not data[i][1]['joint']['fall']]
    near=[i for i in good if data[i][0][5] in ('near','grid') or data[i][0][4]!='wood']
    return sorted(set(neg+list(map(int,rng.choice(good,quota,False)))+list(map(int,rng.choice(near,quota//2,False)))))
def run(tag,workers,generations,pop):
    folder=TMP/tag;folder.mkdir(exist_ok=False)
    data=read('train02')
    src=(HERE/'moment.c').read_text()
    (folder/'moment.c').write_text(src)
    (folder/'plan.json').write_text(json.dumps(dict(model=MODEL,source=sha(src),parent=sha(source()),
        reference=fingerprint(TMP/'train02/stats.gz'),generations=generations,pop=pop,git=subprocess.check_output(['git','rev-parse','HEAD'],text=True).strip())))
    rng=np.random.default_rng(37103)
    start=time.time()
    with ProcessPoolExecutor(workers,initializer=A.init,initargs=(src,None,False)) as pool:
        winners=[]
        # Verify all three matched references. Only student rows are computed below.
        for i in range(0,len(data),128):
            k,g=data[i];assert set(g)==set(BASES)
        for bank in [0,1]:
            best=[np.array(starting[bank])]
            hard=set();archive=[]
            for gen in range(generations):
                amp=[1.,.8,.5,.32,.20][(gen*5)//generations]
                p=[q.copy() for q in best]
                while len(p)<pop:
                    h=best[rng.integers(len(best))]
                    if rng.random()<.3:h=.5*h+.5*best[rng.integers(len(best))]
                    a=h+sd*amp*rng.normal(size=len(h))*(rng.random(len(h))<rng.uniform(.2,1.))
                    a=np.clip(a,lo,hi)
                    if bank:a[1]=max(8.,a[1]);a[0]=max(18.,a[0])
                    p.append(a)
                arms=[seq+seq]+[z.tolist()+seq if not bank else seq+z.tolist() for z in p]
                idx=pool_select(data,bank,range(len(data)),rng,34)
                idx=sorted(set(idx)|hard)
                jobs=[(data[i][0],arms) for i in idx]
                raw=list(pool.map(simulate,jobs))
                for i,r in zip(idx,raw):
                    assert data[i][1]['joint']['hash'][:12]==r[0][4]
                matrix=np.array([[v[:4] for v in row] for row in raw])
                f,d,r,l=matrix.transpose(2,1,0)
                saved=((1-f)*f[0]).sum(1);new=(f*(1-f[0])).sum(1)
                rank=sorted(range(1,len(arms)),key=lambda a:(int(f[a].sum()+2*new[a]),-d[a].sum(),r[a].sum(),l[a].sum()))
                best=[p[a-1] for a in rank[:4]]
                new_ids=np.flatnonzero((1-f[0])*np.any(f[rank[:5]],axis=0))
                hard.update(idx[i] for i in new_ids)
                if len(hard)>48:hard=set(sorted(hard)[-48:])
                summary=[[int(a),int(saved[a]),int(new[a]),int(d[a].sum())] for a in rank]
                archive.append(arms[rank[0]])
                with gzip.open(folder/f'{bank}-{gen:02}.gz','xt') as fo:json.dump(dict(arms=arms,idx=idx,rows=raw,summary=summary),fo)
                print(tag,bank,gen,len(idx),summary[0],len(hard),round(time.time()-start),flush=True)
            winners.append(archive)
            (folder/f'winner{bank}.json').write_text(json.dumps(archive))
    (folder/'final.json').write_text(json.dumps(winners))
if __name__=='__main__':run(sys.argv[1],*map(int,sys.argv[2:]))
