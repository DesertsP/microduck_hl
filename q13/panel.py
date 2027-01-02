"""Factorial assessment with full common-handoff control arms."""
from . import arena as A,stress as P
from .arena import *
from rise import lab
from .velocity import fit
# This pre-registered profile filters the last five observed joint increments.
# It replaces (not adds to) the engine's random velocity delay. IMU untouched.
def fir_engine():
    code=lab.source()
    old='double goal[14],queue[16][14],obs[61]={0},prior[34]={0},s[34],old[24]={0};'
    assert code.count(old)==1
    code=code.replace(old,old+' double qhis[5][14]={{0}};')
    at='memcpy(prior,s,sizeof(s));'
    assert code.count(at)==1
    w=json.loads((HERE/'balance/velocity01/plan.json').read_bytes())['velocity']
    return code.replace(at,'''
    for(int a=0;a<14;a++){
      double q=d->qpos[7+2*a]+d->qpos[8+2*a]-c->home[a];
      const double weight[]={'''+','.join(str(z) for z in w)+'''};
      if(t>=5){
        double v=0.;
        for(int h=0;h<5;h++)v+=weight[h]*(h==0?q-qhis[0][a]:qhis[h-1][a]-qhis[h][a]);
        obs[20+a]=(double)(float)(50.*v);
      }
      for(int h=4;h>0;h--)qhis[h][a]=qhis[h-1][a];
      qhis[0][a]=q;
    }
    '''+at)
def configure(status,ext,variants):
    global run_plain
    engine=fir_engine() if status=='fir' else lab.source()
    with patch.object(lab,'source',lambda:engine):
        P.init(ext,variants)
    run_plain=A.run
def one(job):
    k,names=job
    if len(k)>7:
        assert not k[2]
        P.push=(150+k[1]+k[7],k[8])
    else:P.push=None
    g={}
    for name in names:
        if name=='teacher_joint':
            old=A.obj.default
            A.obj.default=A.obj.dll.candidate
            try:v=run_plain(k[:7],'onnx')
            finally:A.obj.default=old
        else:v=run_plain(k[:7],name)
        g[name]=v
    assert g['q12']['prefix']==g['onnx']['prefix']
    assert len(set(v['prefix'] for n,v in g.items() if n not in ('q12','onnx')))==1
    return k,g
def launch_panel(tag,keys,ext,variants,workers,profile='original',common=True):
    assert profile in ['original','fir']
    keys=list(keys); assert len(set(keys))==len(keys)
    names=BASES+(['teacher_joint'] if common else [])+list(variants)
    d=TMP/tag;d.mkdir(exist_ok=False)
    engine=fir_engine() if profile=='fir' else lab.source()
    plan=dict(names=names,keys=keys,model=MODEL,scale=1,filter=[.5,.7],hz=50,profile=profile,engine=sha(engine),
      git=subprocess.check_output(['git','rev-parse','HEAD'],text=True).strip(),driver=fingerprint(__file__),
      params={n:(k,fingerprint(w) if w else '') for n,(k,w) in variants.items()},
      controller=sha(source()),ext=sha(ext))
    (d/'plan.json').write_text(json.dumps(plan))
    (d/'student.c').write_bytes(ext.encode())
    start=time.time()
    with ProcessPoolExecutor(workers,initializer=configure,initargs=(profile,ext,variants)) as pool,gzip.open(d/'stats.gz','xt',compresslevel=3) as f:
        for i,row in enumerate(pool.map(one,((k,names) for k in keys),chunksize=3),1):
            f.write(json.dumps(row,allow_nan=False)+'\n')
            if not i%250:print(tag,i,len(keys),round(time.time()-start),flush=True)
    (d/'end.json').write_text(json.dumps(dict(n=i,sha=fingerprint(d/'stats.gz'),seconds=time.time()-start)))
    show(tag)
def show(tag):
    rows=A.read(tag)
    print(tag,len(rows),'falls / done / saved / new / lost / limits / refusals',flush=True)
    for name in rows[0][1]:
        c=Counter()
        for k,g in rows:
            a=g['joint'];v=g[name]
            c.update(f=v['fall'],done=v['done'],save=a['fall'] and not v['fall'],new=not a['fall'] and v['fall'],
              lost=a['done'] and not v['done'],limit='limit' in v['hard'],refuse=v['refused'])
        print(name,*c.values(),flush=True)
if __name__=='__main__':
    for arg in sys.argv[1:]:show(arg)
