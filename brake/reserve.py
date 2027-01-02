"""Small search around late-onset seat-only braking, focus rear regressions."""
from .pulse import bank,ranking,test,install,plan,OUT,read,np,gzip,json,time,ProcessPoolExecutor,sys
def perturb(x,rng,temp):
    p=x.copy()
    groups=[
        ([0,1,2,3,8,9,10,11],[20,.023,.019,.014,.2,2,.19,.21]),
        ([4,5,6,7],[.025,.04,.06,.05]),
        ([28,29,30,31,32,33,34],[.09,.17,.018,.022,.018,.04,.05]),
        ([36,37,38],[.022,.031,.027]),
        ([39,40,41],[.003,.008,.03])]
    for i,(idx,s) in enumerate(groups):
        if rng.random()<.41:continue
        for j,v in zip(idx,s):
            if rng.random()<.67:p[j]+=round(float(rng.normal()*temp*v),6)
    for j,l,h in [(0,64,158),(1,.04,.2),(2,.01,.18),(3,.016,.2),(8,.0,.94),(9,1.,18.),(11,.1,1.),(28,.0,.5),(29,0.,1.),(6,.05,.35),(34,-.1,.24)]:
        p[j]=round(max(l,min(p[j],h)),6)
    p[0]=int(round(p[0]))
    return p
def launch(n):
    data=bank()
    tag='reserve01'
    rng=np.random.default_rng(971806)
    d=plan(tag,[k for k,g in data],{},ref=['bank01','bank02','bank03'],module='reflex3.c')
    mp=json.loads((OUT/'phase01/plan.json').read_bytes())['options']
    p=mp['A4t104']
    elite=[p,mp['A5r'],mp['A13t104']]
    begin=time.time()
    bins=[[],[],[],[],[],[]]
    for i,(k,g)in enumerate(data):
        j=4 if len(k)==7 else 2 if k[-1]<0 else 0
        bins[j+int(not g['student']['fall'])].append(i)
    with ProcessPoolExecutor(n,initializer=install,initargs=({'init':p},'original','reflex3.c'))as pool:
        for j in range(8):
            cfg={'anchor':p}
            for i in range(14):
                parent=elite[i%len(elite)]
                cfg[str(i)]=parent if i<3 else perturb(p if i%5==0 else parent,rng,.95*.34**(j/8))
            ids=[i for a,m in zip(bins,[39,28,11,40,6,24])for i in rng.choice(a,size=m,replace=False)]
            rows=[]
            with gzip.open(d/f'g{j:02}.gz','xt',compresslevel=2)as f:
                f.write(json.dumps(cfg)+'\n')
                for i,(k,g)in zip(ids,pool.map(test,((data[i][0],cfg)for i in ids))):
                    assert k==data[i][0]
                    u=dict(data[i][1],**g)
                    assert len({v['prefix']for x,v in u.items()if x not in ('q12','onnx')})==1
                    assert len({(v['lag'],v['imu'])for v in u.values()})==1
                    f.write(json.dumps([k,u],separators=(',',':'))+'\n')
                    rows.append((k,u))
            ranks=ranking(rows,cfg)
            elite=[]
            for r in ranks:
                if r[3]not in elite:elite.append(r[3])
                if len(elite)==4:break
            print(tag,j,ranks[0][-1],round(time.time()-begin),flush=True)
            (d/f'rank{j:02}.json').write_text(json.dumps(ranks))
    (d/'end.json').write_text(json.dumps(dict(gens=8,seconds=time.time()-begin)))
if __name__=='__main__':launch(int(sys.argv[1]))
