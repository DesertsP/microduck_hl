"""Measure actual trajectory error against independent teacher traces.
No teacher access in the tested pure C controller.
"""
from . import arena as A,panel,stress as P
from .arena import *
def composite(base=None):
    # Student runs the protected joint core once. Early transfer and landing
    # feedback use disjoint clock regions with a 5 frame crossfade before step.
    main=base if base else P.combined()
    early=(HERE/'regions.c').read_text()
    helpers,body=early.split('static int student(')
    signature='static int student('+body.split('{',1)[0]+'{'
    body=body.split('{',1)[1].replace('params[','mixg[')
    body=body.replace('int rc=duck_action(p,s,o,u,flags,slot);','int rc=inner(p,s,o,u,flags,slot);')
    body=body.replace('if(rc||slot!=SITSTAND||t<0||t>=300)return rc;', '''if(rc||slot!=SITSTAND||t<0||t>=121)return rc;
    const double *mixg=params+60;''')
    body=body.replace('if(mix<=0.)','mix*=bound((121.-t)/5.,0.,1.);\n    if(mix<=0.)')
    return helpers+main.replace('static int student(',signature.replace('student','early')+body+'\nstatic int student(').replace('int rc=inner(p,s,o,u,flags,slot);\n    if(rc || slot','int rc=early(p,s,o,u,flags,slot);\n    if(rc || slot')
def measure(k,names,audit=False):
    begin=230*int(k[2])
    rise=begin+150+k[1]
    split=[(begin+50,begin+100),(begin+100,rise),(rise,rise+32),(rise+32,rise+100),(rise+100,rise+200)]
    traces={}
    def capture(func):
        def wrapped(act,x,p):
            a=func(act,x,p)
            traces[current]=a.copy()
            return a
        return wrapped
    raw=A.raw;teacher=A.session
    A.raw=capture(raw);A.session=capture(teacher)
    results={}
    try:
        for current in names:
            if current=='teacher_joint':
                old=A.obj.default;A.obj.default=A.obj.dll.candidate
                try:results[current]=A.run(k,'onnx')
                finally:A.obj.default=old
            else:results[current]=A.run(k,current)
    finally:A.raw,A.session=raw,teacher
    target=traces['teacher_joint']
    def rms(v):return round(float(np.sqrt(np.mean(v*v))),5)
    for n,z in traces.items():
        # Engine columns 22:36 are joint observations relative to home. They
        # include encoder noise. Commands never substitute for achieved motion.
        e=results[n]
        e['joints_deg']=[rms(np.degrees(z[i:j,22:36]-target[i:j,22:36])) for i,j in split]
        e['height_mm']=[rms((z[i:j,2]-target[i:j,2])*1000) for i,j in split]
        e['speed_deg']=[rms(np.degrees(z[i:j,36:50]-target[i:j,36:50])) for i,j in split]
        e['max_jump']=float(np.max(abs(np.diff(z[begin:rise+200,64:78],axis=0))))
        if audit:
            delta=abs(z[:,64:78]-z[:,78:92])
            e['clip_frames']=int((delta>1e-7).any(axis=1).sum())
            e['clip_max']=round(float(delta.max()),7)
            e['clip_axis']=[int(x) for x in (delta>1e-7).sum(axis=0)]
            assert bool(e['clip_frames'])==('limit' in e['hard'])
    return k,results
def work(job):return measure(*job)
def assess(tag,keys,variants,n,src):
    keys=list(keys);names=BASES+['teacher_joint']+list(variants)
    dest=TMP/tag;dest.mkdir(exist_ok=False)
    (dest/'plan.json').write_text(json.dumps(dict(model=MODEL,scale=1,filter=[.5,.7],keys=keys,names=names,
      controller=sha(source()),ext=sha(src),git=subprocess.check_output(['git','rev-parse','HEAD'],text=True).strip(),
      params={n:(k,fingerprint(w) if w else '') for n,(k,w) in variants.items()})))
    (dest/'student.c').write_bytes(src.encode())
    with ProcessPoolExecutor(n,initializer=panel.configure,initargs=('original',src,variants)) as pool,gzip.open(dest/'stats.gz','xt') as f:
        for i,row in enumerate(pool.map(work,((k,names) for k in keys),chunksize=3),1):
            f.write(json.dumps(row)+'\n')
            if i%100==0:print(tag,i,flush=True)
    (dest/'end.json').write_text(json.dumps(dict(n=i,sha=fingerprint(dest/'stats.gz'))))
    panel.show(tag)
def groups():
    par=P.knobs()['2_32'][0]+[0.]*5
    variants={}
    for idx in [1,2]:
        for d,u in ([(0,0),(.3,0),(.08,.08)] if idx==1 else [(.1,0),(.3,0),(.7,0),(1.,0),(.3,.1),(.3,.2),(.3,.45),(0.,.08)]):
            variants[f'r{idx}_{d}_{u}']=(par+[d,u,0.,0.,.7,.75,1.,3.],TMP/f'table0{idx}.npy')
    return variants
if __name__=='__main__':
    src=composite()
    assert 'int rc=early(' in src
    assess('motion01',design(12155000,52),groups(),4,src)
