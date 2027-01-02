"""Read-only recomputation from JSON lines. Rates are reported as counts."""
import json,gzip,hashlib,collections,os
from pathlib import Path
os.environ['OPENBLAS_NUM_THREADS']='1'
import numpy as np
root=Path(__file__).parent
base=root/'evidence'
def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
def load(prefix):
    a=[]
    for p in sorted(base.glob(prefix+'*.gz')):
        with gzip.open(p,'rt')as f:a.extend(map(json.loads,f))
    return a
def quant(a,p=50):return round(float(np.percentile(a,p)),5) if len(a) else None
def pct(a,b):return round(100*a/b,3) if b else None
def rate(a):
    v=[int(x)for x in a if x is not None]
    return [sum(v),len(v),pct(sum(v),len(v))]
def ci(rows,key,machine,other=0):
    # Cluster by machine; resample the paired clusters, not individual waves.
    groups=collections.defaultdict(lambda:[0,0,0,0])
    for job,g in rows:
        z=groups[machine(job)]
        for index,arm in enumerate([1,other]):
            v=key(g[arm])
            if v is not None:z[2*index]+=v;z[2*index+1]+=1
    a=np.array(list(groups.values()),float)
    if not len(a) or a[:,1].sum()==0 or a[:,3].sum()==0:return None
    rng=np.random.default_rng(4069)
    values=[]
    for _ in range(20):
        z=a[rng.integers(len(a),size=(100,len(a)))].sum(1)
        z=z[(z[:,1]>0)&(z[:,3]>0)]
        values.extend(100*(z[:,0]/z[:,1]-z[:,2]/z[:,3]))
    x=a.sum(0)
    return [round(float(100*(x[0]/x[1]-x[2]/x[3])),4),quant(values,2.5),quant(values,97.5),len(groups)]
def lifetime(a):
    f=[r for r in a if r['fall']>=0]
    u=[r for r in f if r['stable']>=0]
    m=[r for r in f if r['continued']!=None]
    d=[.02*(r['stable']-r['fall'])for r in u]
    return dict(n=len(a),north=rate(r['north']for r in a),fall=len(f),up=rate(r['stable']>=0 for r in f),
        stable_resume=rate(r['continued'] for r in m),
        old_resume=rate(r['served']>=0 and r['stable_end'] and r['relapse']<0 for r in m),
        repeat=rate(r['relapse']>=0 for r in u),repeat5=rate(r['repeat5'] for r in u if not r['short5']),
        early=sum(r['relapse']>=0 and (r['ready']<0 or r['relapse']<r['ready'])for r in u),
        external=sum(r['external']for r in u),short5=sum(r['short5']for r in u),late4=sum(r['late4']for r in f),
        time=quant(d),p95=quant(d,95),all_time=quant(d+[24]*(len(f)-len(u))),
        service=quant([.02*(r['served']-r['fall']) for r in m if r['served']>=0]),
        heading=quant([r['heading'] for r in u]),replay=sum(r['replay']for r in a),
        head=quant([r['head_ns']for r in f]),nonfeet=quant([r['sum_ns']for r in f]),
        head100=quant([r['head100']for r in f]),idle=quant([r['idle']for r in f]),
        peaks=[quant([r['peaks'][i]for r in a],95) for i in range(4)],
        worst=[quant([r['peaks'][i]for r in a],100) for i in range(4)],
        loads=[quant([r['peak_load'][i]for r in a],95) for i in range(3)],
        clip=rate(r['clip']>0 for r in a),slip=quant([r['slip']for r in a]),
        gain=quant([r['gain'] for r in a]),turn=quant([r['effective'] for r in a if r['axis']=='rad']),
        meters=quant([r['effective']for r in a if r['axis']=='m']),refused=sum(r['refused']>0 for r in a))
def paired_peaks(rows,i):
    z=collections.defaultdict(list)
    for (_,job),g in rows:z[job[0][0]].append([g[k]['peaks'][i]for k in [0,1]])
    a=np.array(list(z.values()))
    rng=np.random.default_rng(105)
    vals=[]
    for _ in range(40):
        b=a[rng.integers(len(a),size=(25,len(a)))].reshape(25,-1,2)
        p=np.percentile(b,95,axis=1)
        vals.extend((p[:,1]/np.maximum(p[:,0],.001)-1)*100)
    return [quant(vals,2.5),quant(vals,97.5)]
def longreport(rows):
    main=[(job,g)for job,g in rows if g[0]['north']!=None]
    groups={'all':main,'single':[v for v in main if v[0][1][-1]!='again'],
            'common':[v for v in main if v[0][1][-1]=='live' and all(v[1][i]['fall']>=0 for i in [0,1,3])],
            'moving':[v for v in main if v[0][1][-1] in ('live','again')]}
    for tag in ['live','again','halt','cancel','fault','denied','stop','blocked']:
        groups[tag]=[v for v in rows if v[0][1][-1]==tag]
    a={name:[lifetime(list(col))for col in zip(*(g for _,g in values))] for name,values in groups.items()}
    m=lambda job:job[1][0][0]
    a['ci']=dict(north=ci(main,lambda r:r['north'],m),resume=ci(main,lambda r:r['continued'],m),
        up=ci(main,lambda r:None if r['fall']<0 else r['stable']>=0,m),
        repeat=ci(groups['single'],lambda r:None if r['stable']<0 else r['relapse']>=0,m),
        head=paired_peaks(main,0),trunk=paired_peaks(main,2))
    a['tasks']={t:[lifetime(list(col))for col in zip(*(g for (_,job),g in groups['live']if job[0][1]==t))]for t in sorted({job[0][1]for (_,job),g in main})}
    return a
def brief(rows):
    cols=list(zip(*(g for _,g in rows)))
    return dict(n=len(rows),fall=[sum(r['fall']for r in a)for a in cols],
        success=[sum(r['success']for r in a)for a in cols],
        hard=[sum(bool(r['hard'])for r in a)for a in cols],
        pairs=[[sum(r[i]['fall']and not r[1]['fall']for _,r in rows),sum(r[1]['fall']and not r[i]['fall']for _,r in rows)]for i in [0,2,3]],
        ci=[ci(rows,lambda v:v['fall'],lambda j:j[1][0],i)for i in [0,3]])
def quick(rows):
    m=[v for v in rows if v[0][1][1] not in ('stop','stand') and v[0][1][-1]>0]
    tab={str(level):brief([v for v in m if v[0][1][-1]==level]) for level in sorted({v[0][1][-1]for v in m})}
    tab['motion']=brief(m)
    tab['still']=brief([v for v in rows if v[0][1][1]=='stand' and v[0][1][-1]>0])
    tab['stop']=brief([v for v in rows if v[0][1][1]=='stop' and v[0][1][-1]>0])
    tab['clean']=brief([v for v in rows if v[0][1][-1]==0 and v[0][1][5]=='hit'])
    return tab
def seat(rows):
    groups=collections.defaultdict(list)
    for job,g in rows:
        c=job[1]
        groups['all'].append((job,g))
        typ=('front' if c[-1]>0 else 'back') if len(c)>7 else 'regular'
        groups[typ].append((job,g))
    def one(z):
        return dict(n=len(z),done=[sum(bool(r['done'])for r in a)for a in zip(*(g for _,g in z))],
             fall=[sum(bool(r['fall'])for r in a)for a in zip(*(g for _,g in z))],
             hard=[sum(bool(r['hard'])for r in a)for a in zip(*(g for _,g in z))],
             ci=ci(z,lambda r:r['done'],lambda j:j[1][0]))
    return {t:one(z) for t,z in groups.items()}
def branches(rows):
    a=[g for job,g in rows if g]
    return [dict(n=len(g),up=sum(r['seconds']!=None for r in g),
      seconds=quant([r['seconds'] for r in g if r['seconds']!=None]),
      p95=quant([r['seconds'] for r in g if r['seconds']!=None],95),
      head=quant([r['branch_ns']for r in g]),repeat=sum(r['relapse']>=0 for r in g))
        for g in zip(*a)]
def chain(rows):
    g=collections.defaultdict(list)
    for (c,d,t),r in rows:g[t+str(c[-1])].append(r)
    return {key:[dict(n=len(a),raw=sum(r['raw']>=0 for r in a),fall=sum(r['fall']>=0 for r in a),up=sum(r['up']>=0 for r in a),
        end=sum(r['stable_end'] for r in a),served=sum(r['served']>=0 for r in a),replay=sum(r['replay'] for r in a),
        repeat=sum(r['relapse']>=0 for r in a),done=sum(r['done']>0 for r in a),refusal=sum(bool(r['rc'])for r in a))for a in zip(*z)]for key,z in g.items()}
def compute():
    hashes=json.loads((base/'hashes.json').read_text())
    for name,h in hashes.items():assert sha(base/name)==h,name
    result={}
    for t,fn in [('long',longreport),('seat',seat),('short',quick),('fork',branches),('chain',chain)]:
        rows=load(t)
        if rows:result[t]=fn(rows)
        del rows
    return result
if __name__=='__main__':
    result=compute()
    (root/'results.json').write_text(json.dumps(result,ensure_ascii=False,indent=1))
    print(result.keys())
