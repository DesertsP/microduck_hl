from .shield import *
import re
def cradle(src,table=None):
    marker='static void brace_d('
    decl=('static double cradle_g[100];\nAPI void load_cradle(const double*v){memcpy(cradle_g,v,sizeof(cradle_g));}\n' if table is None
          else 'static const double cradle_g[100]={'+','.join(map(str,np.array(table).ravel()))+'};\n')
    extra=(DIR/'cradle.c').read_text(encoding='utf-8-sig')
    assert src.count(marker)==1 and 'if(k[61])brace_d' in src
    src=src.replace(marker,decl+extra+'\n'+marker)
    return src.replace('if(k[61])brace_d','if(k[61]==7.)cradle_d(o,s,u);\n    else if(k[61])brace_d')
def seed_table():
    text=restore().split('static const double rows[10][18]=')[1].split(';')[0]
    v=np.array(json.loads(text.replace('{','[').replace('}',']')))
    t=np.hstack([v[:5],np.full((5,1),.73),np.full((5,1),.44)])
    t[:,0]=.72;t[:,1]=.38
    return t
def trial(job):
    c,cfg,tab=job
    v=np.asarray(tab,dtype=float,order='C')
    f=api.lab.dll.load_cradle
    f.argtypes=[ct.c_void_p];f.restype=None;f(v.ctypes.data)
    r=evaluate_guard((c,cfg))
    r['sector']=int(api.lab.sims['full'].state[3486])-1
    return r
def cost(rows,base):
    f=np.array([r['fall'] for r in rows],float)
    force=np.array([r['peaks'] for r in rows])/np.array([75.,36.,44.,60.])
    impulse=np.array([r['short'] for r in rows])/np.array([1.3,.5,.72,.9])
    head=np.mean([0<=r['first_head']==r['impact'] for r in rows])
    w=np.array([1.,.55,.55,.16])
    x=(force**2+.62*impulse**2)@w
    rec=np.mean([not p['fall'] and r['fall'] for r,p in zip(rows,base)])
    return float(x.mean()+.23*np.percentile(x,90)+.48*head+12.*f.mean()+5.*rec)
def save(folder,i,rows):
    with gzip.open(folder/f'{i}.gz','xb',compresslevel=1) as f:
        for row in rows:f.write((dump(row)+'\n').encode())
def optimize(tag,initial,workers=4,n=36,pop=12,each=42,start=91220000,policy=None,prior=None,loss=cost):
    folder=STORE/tag;folder.mkdir(exist_ok=False)
    cfg=guard(initial,7,0,0)
    cases=grid(start,1296,[.44,.54,.68,.84,1.,1.2],False)
    src=cradle(shielded() if policy is None else policy)
    (folder/'code.c').write_bytes(src.encode())
    (folder/'meta.json').write_text(dump(dict(cfg=cfg,n=n,pop=pop,each=each,cases=cases,source=sha(src.encode()))))
    Lab(source=src)
    suite.execute(tag+'/control',cases,['base','execution'],['full'],workers,restore())
    st=time.time()
    rng=np.random.default_rng(301+start-91220000)
    center=seed_table() if prior is None else np.array(prior)
    lo=np.array([.59,.3,.15,.0]+[-.85]*14+[.22,.22])
    hi=np.array([.89,.60,1.,1.]+[.85]*14+[1.,.85])
    std=np.array([.04,.055,.13,.2]+[.21]*14+[.15,.09])
    if prior is not None:
        std*=.67;lo[:2]=[.67,.35];center=np.clip(center,lo,hi)
    trace=folder/'search.jsonl'
    with ProcessPoolExecutor(workers,initializer=init,initargs=(src,)) as pool,trace.open('x') as f:
        off=center.copy();off[:,0]=2.
        ref=list(pool.map(trial,((c,cfg,off) for c in cases),chunksize=6))
        save(folder,'initial',ref)
        bins=[[i for i,r in enumerate(ref) if r['sector']==j] for j in range(5)]
        print(tag,'start',list(map(len,bins)),metrics(ref),round(time.time()-st),flush=True)
        assert all(len(x)>=each for x in bins)
        for it in range(n):
            ix=np.array([rng.choice(g,size=each,replace=False) for g in bins])
            delta=rng.normal(size=((pop-2)//2,5,20))
            delta=np.concatenate([delta,-delta],axis=0)*std*(1.-.56*it/n)
            mat=np.tile(center,(pop,1,1))
            mat[1]=off if it==0 else best
            mat[2:]=np.clip(mat[2:]+delta,lo,hi)
            jobs=((cases[i],cfg,v) for v in mat for i in ix.ravel())
            data=list(pool.map(trial,jobs,chunksize=6))
            save(folder,it,data)
            costs=np.zeros((pop,5))
            for j,group in enumerate(ix):
                for k in range(pop):
                    pos=(k*5+j)*each
                    g=data[pos:pos+each]
                    assert all(r['sector']==j for r in g)
                    costs[k,j]=loss(g,[ref[i] for i in group])
            order=costs.argsort(0)
            best=mat[order[0],np.arange(5)]
            elite=mat[order[:4],np.arange(5)]
            center=np.clip(center*.18+np.average(elite,axis=0,weights=[.45,.28,.18,.09])*.82,lo,hi)
            f.write(dump(dict(it=it,ix=ix.tolist(),mat=mat.tolist(),cost=costs.tolist(),center=center.tolist()))+'\n');f.flush()
            print(tag,it,round(time.time()-st),round(costs[0].mean(),3),round(costs.min(0).mean(),3),flush=True)
def table(tag,i=-1):
    return json.loads((STORE/tag/'search.jsonl').read_text().splitlines()[i])['center']
if __name__=='__main__':
    cfg=json.loads((STORE/'audit/mt40/config.json').read_text())
    optimize('cradle1',cfg,4,32,12,40)


