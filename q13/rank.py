"""Evaluate complete candidates. Reuse verified development baselines only."""
from . import panel as D, arena as A,forensics as F,motion as M
from .arena import *
def compare(job):
    k,names=job
    D.P.push=(150+k[1]+k[7],k[8]) if len(k)>7 else None
    if 'teacher_joint' in names:return D.one(job)[1]
    return {name:A.run(k[:7],name) for name in names}
def paired(tag,base,variants,src,workers,limit=0):
    parent=TMP/base
    ref=read(base)
    design=json.loads((parent/'plan.json').read_bytes())
    profile=design['profile']
    assert design['model']==MODEL and design['controller']==sha(source()) and design['keys']==[k for k,g in ref]
    assert design['engine']==sha(D.fir_engine() if profile=='fir' else D.lab.source())
    if limit:ref=ref[:limit]
    keys=[k for k,g in ref];names=BASES+['teacher_joint']
    for n in names:assert all(n in g for k,g in ref)
    dest=TMP/tag;dest.mkdir(exist_ok=False)
    plan=dict(names=names+list(variants),keys=keys,model=MODEL,scale=1,filter=[.5,.7],hz=50,profile=profile,
      reference=base,archive=fingerprint(parent/'stats.gz'),engine=design['engine'],git=subprocess.check_output(['git','rev-parse','HEAD'],text=True).strip(),
      params={n:(k,fingerprint(w) if w else '') for n,(k,w) in variants.items()},controller=sha(source()),ext=sha(src))
    (dest/'plan.json').write_text(json.dumps(plan))
    (dest/'student.c').write_bytes(src.encode())
    start=time.time()
    jobs=[(k,list(variants)+(names if i%211==0 else [])) for i,k in enumerate(keys)]
    with ProcessPoolExecutor(workers,initializer=D.configure,initargs=(profile,src,variants)) as pool,gzip.open(dest/'stats.gz','xt',compresslevel=3) as f:
        for i,((key,g),out) in enumerate(zip(ref,pool.map(compare,jobs,chunksize=2)),1):
            for n in names:
                if n in out:assert out[n]==g[n],(n,key)
            for n in variants:assert out[n]['prefix']==g['joint']['prefix']
            if 'step' in out:assert out['step']['hash']==g['step']['hash']
            v={n:g[n] for n in names}
            v.update(out)
            f.write(json.dumps([key,v],separators=(',',':'))+'\n')
            if not i%250:print(tag,i,len(keys),round(time.time()-start),flush=True)
    assert i==len(keys)
    (dest/'end.json').write_text(json.dumps(dict(n=i,sha=fingerprint(dest/'stats.gz'),seconds=time.time()-start)))
    D.show(tag)
def regular(tag):
    return json.load(open(TMP/tag/'plan.json'))
def branches():
    folder=TMP/'capture03'
    origin=regular('capture03')['params']
    variants={'step':(origin+[0]*5,None)}
    for gen in [3,8,14,20,25]:
        z=json.load(gzip.open(folder/f'{gen:02}.gz'))
        v=z['vectors'][z['rank'][0][0]]
        if v not in [k[:55] for k,w in variants.values()]:
            variants['g'+str(gen)]=(v+[0]*5,None)
    for i,z in enumerate(json.load(open(folder/'final.json'))[:3]):
        if z not in [k[:55] for k,w in variants.values()]:variants['runner'+str(i)]=(z+[0]*5,None)
    for name,z in [('step',origin),('best',json.load(open(folder/'final.json'))[0])]:
        variants[name+'Grace']=(z+[45,.07,.55,6.,1.05],None)
        variants[name+'Retry']=(z+[1,.07,.55,6.,1.0],None)
        variants[name+'Long']=(z+[112,.04,.23,8.,1.0],None)
    return variants
def ranking(tags):
    tables=[]
    for tag in tags:
        rows=read(tag)
        totals={}
        for name in rows[0][1]:
            v=[g[name] for k,g in rows];a=[g['joint'] for k,g in rows]
            totals[name]=dict(f=sum(x['fall'] for x in v),done=sum(x['done'] for x in v),
              new=sum(not y['fall'] and x['fall'] for x,y in zip(v,a)),n=len(v))
        tables.append(totals)
    def rank(n):
        # Prioritize routine falls. Each panel uses paired rescue/loss counts.
        z=[t[n] for t in tables]
        value=sum((x['f']+.15*x['new'])/x['n']*w for x,w in zip(z,[.48,.22,.30]))
        return (value,-sum(x['done'] for x in z))
    names=sorted((set(tables[0])-set(BASES)-{'teacher_joint'}),key=rank)
    report={n:[t[n] for t in tables] for n in names+BASES+['teacher_joint']}
    print([(n,[x['f'] for x in report[n]]) for n in report],flush=True)
    return names,report
def run(workers):
    variants=branches()
    tags=[]
    for suffix in ['original','fir','push']:
        tag='rank01'+suffix
        paired(tag,'dev01'+suffix,variants,F.augmented(),workers)
        tags.append(tag)
    names,report=ranking(tags)
    with (TMP/'rank01.json').open('x') as f:json.dump(dict(names=names,summary=report),f,indent=1)
if __name__=='__main__':run(int(sys.argv[1]))
