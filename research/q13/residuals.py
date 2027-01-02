"""What diverges first? Match archived closed trials, then replay issued targets.
Only the commanded-target diagnostic sees actual future commands. No outcome fitting.
"""
from . import fit_down as F, cross as C
from .arena import *
def init():
    C.prepare(False)
def run(job):
    i,j,par=job
    r=F.r;F.N.use(i)
    end=[91,59][i]
    start=-150-F.N.wait
    ref=r.real[r.T+start:r.T+end]
    original=F.L.act
    def target(h,t,*args):
        # No measured motion or teacher output. Use the actual actuator command.
        return r.x['u'][r.T+t]-r.home,0
    def measure(actor):
        seq=[]
        def track(h,t,*args):
            value,rc=(target if actor=='issued' or (actor=='riseIssued' and t>=0) else original)(h,t,*args)
            seq.append((t,value.copy()))
            return value,rc
        with patch.object(F.L,'act',track):
            y,f=F.run(i,par,'q12' if actor in ('issued','riseIssued') else actor,last=end)
        desired=np.array([u+r.home for t,u in seq])
        cmd=r.x['u'][r.T+start:r.T+start+len(seq)]
        assert len(y)==len(ref)
        def pitch(a):return np.degrees(np.arctan2(a[:,14],-a[:,16]))
        def rms(z):return round(float(np.sqrt(np.mean(z*z))),4) if z.size else None
        def avg(z):return round(float(np.mean(z)),4)
        rows=[]
        for lo,hi in [(-12,0),(0,10),(10,20),(20,30),(30,45),(45,59),(59,71),(71,81),(81,91)]:
            if hi>end:continue
            w=slice(lo-start,hi-start)
            e=np.degrees(y[w,:14]-ref[w,:14])
            de=np.degrees(desired[w]-cmd[w])
            delta=pitch(y[w])-pitch(ref[w])
            rows.append(dict(frames=[lo,hi],angle=rms(delta),bias=avg(delta),gyro=rms(y[w,18]-ref[w,18]),
                q=rms(e),cmd=rms(de),cmd_frames=len(de),
                # Mirror about joint axis to combine both legs.
                legs=[avg((e[:,a]-e[:,a+9])*.5) for a in (2,3,4)]))
        return dict(rows=rows,fault=f)
    return [i,j],{n:measure(n) for n in ('q12','joint','onnx','riseIssued')}
def launch(n):
    src=HERE/'balance/distribution01'
    keys=json.loads((src/'lock.json').read_bytes())
    plants=json.loads((src/'input.json').read_bytes())
    jobs=[(i,j,plants[j]) for j in keys[:32]+keys[256:288] for i in [0,1]]
    d=TMP/'residual02';d.mkdir(exist_ok=False)
    (d/'plan.json').write_text(json.dumps(dict(keys=[v[:2] for v in jobs],model=MODEL,filter=[.5,.7],hz=50,
       parent=sha(source()),inputs=fingerprint(src/'input.json'),source=fingerprint(__file__))))
    first=dict((tuple(k),g) for k,g in map(json.loads,gzip.open(TMP/'residual01/rows.gz')))
    with ProcessPoolExecutor(n,initializer=init) as pool,gzip.open(d/'rows.gz','xt') as f:
        for j,item in enumerate(pool.map(run,jobs,chunksize=2),1):
            assert all(item[1][a]==first[tuple(item[0])][a] for a in BASES)
            f.write(json.dumps(item,allow_nan=False)+'\n')
    (d/'end.json').write_text(json.dumps(dict(n=j,sha=fingerprint(d/'rows.gz'))))
if __name__=='__main__':launch(int(sys.argv[1]))
