"""Post-lock diagnostics. Old 99/controls and new paired failures, not new scores."""
from .holdout import *
def motion(y,t):
    a=y[-300:].astype(float)
    q=a[:,3:7].T
    tilt=np.degrees(np.arctan2(2*(q[0]*q[2]-q[1]*q[3]),1-2*(q[1]**2+q[2]**2)))
    out={}
    for j in [t-1,t+5,t+10,t+14,199,205]:
        z=a[j]
        out[str(j)]=[round(float(x),5) for x in [tilt[j],50*(tilt[j]-tilt[j-1]),
              50000*(z[0]-a[j-1,0]),int(min(z[7],z[8])>.2),
              .5*np.degrees(z[24]-z[33]),.5*np.degrees(z[25]-z[34]),.5*np.degrees(z[26]-z[35])]]
    return out
def replay(item):
    k,g=item
    traces=[]
    def bind(fn):
        def record(*a):
            z=fn(*a)
            traces.append(motion(z,k[7]))
            return z
        return record
    with patch.object(A,'raw',bind(A.raw)),patch.object(A,'session',bind(A.session)):
        _,r=action((k,NAMES+['locked']))
    for n in g:
        for field in ['hash','prefix','fall','done','refused','tick']:assert g[n][field]==r[n][field],(n,k,field)
    assert len(traces)==len(r)
    for v,w in zip(r.values(),traces):v['motion']=w
    return k,r
def launch(group,n):
    tag='follow_'+group
    parent='teacher01' if group=='old' else 'final_push'
    rows=read(parent,OUT)
    if group=='new':
        rows=[(k,g)for k,g in rows if k[-1]>0 and ((g['student']['fall']and g['teacher_joint']['done'])or (g['locked']['fall']and not g['student']['fall']))]
    d=OUT/tag;d.mkdir(exist_ok=False)
    lock=DIR/'freeze'
    meta=stamp(tag,[k for k,g in rows],lock,'original')
    meta.update(parent=fingerprint(OUT/parent/'stats.gz'),script=fingerprint(__file__))
    (d/'plan.json').write_text(json.dumps(meta))
    with ProcessPoolExecutor(n,initializer=setup_locked,initargs=(lock,'original'))as pool,gzip.open(d/'stats.gz','xt')as f:
        for i,row in enumerate(pool.map(replay,rows,chunksize=3),1):f.write(json.dumps(row,allow_nan=False)+'\n')
    assert i==len(rows)
    (d/'end.json').write_text(json.dumps(dict(n=i,sha=fingerprint(d/'stats.gz'))))
if __name__=='__main__':launch(sys.argv[1],int(sys.argv[2]))
