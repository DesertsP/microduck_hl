from .lifecycle import *
from . import mission as flow
def update(src,g=None):
    mark='static int manage_r('
    params=('static double launch_g[10];\nAPI void set_launch(const double*k){memcpy(launch_g,k,sizeof(launch_g));}\n'
            if g is None else 'static const double launch_g[10]={'+','.join(map(str,g))+'};\n')
    src=src.replace(mark,params+(DIR/'relaunch.c').read_text(encoding='utf-8-sig')+'\n'+mark)
    a=src.index('            /* A fresh velocity ramps')
    b=src.index('        }',a)
    src=src[:a]+'            launch_d(o,s,launch_g);\n'+src[b:]
    return src.replace('r[9]=0.;\n            r[12]=0.;','r[9]=r[10]=0.;\n            r[12]=0.;')
def trial(job):
    c,k,g=job
    world=flow.world
    f=world.dll.set_launch
    f.argtypes=[ct.c_void_p];f.restype=None
    a=np.array(g,float)
    f(a.ctypes.data)
    r,d=entry(c,k,'ok','test',world)
    y,z,log,x=d
    i=r['walk'];j=r['halt']
    assert i>=0
    if j<0:j=len(y)
    v=x[349,:3]
    r['served']=bool(r['relapse']<0 and r['upright'] and success(y,i,j-1,v))
    r['motion']=motion(y,i,j-1,v) if j-i>1 else None
    r['dual']=bool(r['served'] and (k==1 or r['motion']['actual'][0]>.04))
    return r
def candidates():
    yield [16.,60.,0.,0.,0.,0.,0.,0.,0.,0.]
    for t in [8.,16.]:
        for period in [48.,100.,180.]:
            for a,b,c,d in [(1.25,.16,.4,.25),(2.4,.12,.45,.4),(1.6,.28,.65,.27)]:
                yield [t,period,.36,.48,.42,d,a,b,c,.12]
def test(name='return1',workers=4):
    src=update(recorded('mt40'))
    folder=STORE/name;folder.mkdir(exist_ok=False)
    rows=load(STORE/'mission1/recover')
    jobs=[(c,k,r['test']) for c,k,f,r in rows if r['test']['walk']>=0]
    configs=list(candidates())
    (folder/'trials.json').write_text(dump(dict(jobs=jobs,configs=configs,source=sha(src.encode()))))
    with ProcessPoolExecutor(workers,initializer=setup,initargs=(src,)) as pool:
        for i,g in enumerate(configs):
            out=list(pool.map(trial,((c,k,g) for c,k,r in jobs),chunksize=2))
            assert all(r['pred']==p['pred'] and r['up']==p['up'] for (c,k,p),r in zip(jobs,out))
            with gzip.open(folder/f'{i}.gz','xb') as f:
                for r in out:f.write((dump(r)+'\n').encode())
            print(i,len(out),sum(r['relapse']>=0 for r in out),sum(r['dual'] for r in out),sum(r['served'] for r in out),flush=True)
if __name__=='__main__':test()

