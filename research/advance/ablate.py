"""Explain the sealed feedback on 91-series development machines only.
The activation marker exists only in this separately compiled experiment.
"""
from .totals import *
from .verify import records
LABELS=['unaltered','phase','support','landing','gait','slowdown','mirror','protection',
        'shaping','rapid','projection']
def instrument(src):
    marker='API int candidate('
    extra='''static int diag_t,diag_on,diag_mode;
API void disable_at(int t,int mode){diag_t=0;diag_on=t;diag_mode=mode;}
'''
    k='    double*a=s+3200,x[51];'
    assert src.count(marker)==1 and src.count(k)==1
    src=src.replace(marker,extra+marker).replace(k,'''    int mode=diag_t++>=diag_on?diag_mode:0;
    if(mode==1)gains_d[30]=0.;
    if(mode==2)gains_d[31]=0.;
    if(mode==3)gains_d[32]=0.;
    if(mode==4)gains_d[30]=gains_d[31]=gains_d[32]=0.;
    if(mode==5)gains_d[9]=0.;
    if(mode==6)gains_d[57]=0.;
    if(mode==7)gains_d[61]=0.;
    if(mode==10)gains_d[33]=0.;
'''+k)
    assert src.count('if(k[47])shape_d')==1 and src.count('if(knob_b[0]<-2.)rapid_d')==1
    return src.replace('if(k[47])shape_d','if(mode!=8 && k[47])shape_d').replace(
            'if(knob_b[0]<-2.)rapid_d','if(mode!=9 && knob_b[0]<-2.)rapid_d')
def init_probe(src):
    global lab,trigger
    lab=Lab(False,True,False,src)
    trigger=lab.dll.disable_at
    trigger.argtypes=[ct.c_int,ct.c_int];trigger.restype=None
def probe(c):
    assert 91000000<=c[0]<92000000
    result=[]
    for i,_ in enumerate(LABELS):
        trigger(c[3],i)
        d=lab.simulate(c,'test')
        r=measurement.measure(c,d)
        if i==0:reference=d[0][:c[3]].copy()
        else:assert np.array_equal(reference,d[0][:c[3]])
        result.append({k:r[k] for k in ['fall','success','hard','sat','span','slip','steps','impact','first_head','hash','peaks','short','recovery']})
    return c,result
def cases():
    return [c for c in grid(91300000,1296,LEVELS,False) if c[1] in TASKS[1:-1]]
def run_probe(workers):
    source=locked()
    src=instrument(source)
    folder=STORE/'explain';folder.mkdir()
    init_probe(src)
    (folder/'design.json').write_text(dump(dict(locked=sha(source.encode()),probe=sha(src.encode()),
            cases=cases(),modes=LABELS)))
    st=time.time()
    with ProcessPoolExecutor(workers,initializer=init_probe,initargs=(src,)) as pool,gzip.open(folder/'pairs.jsonl.gz','xb',compresslevel=2) as f:
        for i,r in enumerate(pool.map(probe,cases(),chunksize=1),1):
            f.write((dump(r)+'\n').encode())
            if i%400==0:print(i,len(LABELS)*i,round(time.time()-st),flush=True)
    (folder/'end.json').write_text(dump(dict(n=i,seconds=time.time()-st,sha256=sha((folder/'pairs.jsonl.gz').read_bytes()))))
def report():
    keyset=set(cases())
    assert len(keyset)==9072
    obs=load(STORE/'explain')
    assert [tuple(c) for c,v in obs]==cases()
    ref={tuple(c):g for c,g in records(STORE/'stage/control') if tuple(c) in keyset}
    base={tuple(c):g['full_test'] for c,g in records(STORE/'stage/soft') if tuple(c) in keyset}
    for c,v in obs:assert v[0]['hash']==base[tuple(c)]['hash']
    out=[]
    for j in [None]+LEVELS:
        z=[(c,v) for c,v in obs if j is None or c[-1]==j]
        for i,k in enumerate(LABELS+['base','execution']):
            pairs=[(v[0],v[i] if i<len(LABELS) else ref[tuple(c)]['full_'+k]) for c,v in z]
            g=[a for b,a in pairs]
            a=dict(removed=k,level=j or 'all',n=len(g),falls=sum(r['fall'] for r in g),
               saved=sum(b['fall'] and not r['fall'] for b,r in pairs),
               extra=sum(r['fall'] and not b['fall'] for b,r in pairs),
               success=sum(r['success'] for r in g),limit=sum('limit' in r['hard'] for r in g),
               first=sum(r['impact']==r['first_head']>=0 for r in g),
               head95=median([r['peaks'][0] for r in g],95),trunk95=median([r['peaks'][2] for r in g],95),
               slip=median([r['slip'] for r in g]))
            out.append(a)
            if not j:print(*a.values())
    writecsv(DIR/'results/ablation.csv',out)
if __name__=='__main__':
    if len(sys.argv)>1:run_probe(int(sys.argv[1]))
    report()
