"""Supplement. Keep the continuation path blocked after recovery.
Compare identical external disturbances at the nominal post-resume instant.
"""
from .aftershock import LEVELS
from .recovery import Sequence,packet,PATH
from .statistics import *
from .finalsuite import restore
def init_hold(src):
    global lab
    lab=Sequence(src)
def blocked(record):
    c,k,f,r=record
    b=r['test'];t=b['walk']+40
    angle=(c[0]%8)*np.pi/4
    rows=[]
    for level in (0.,*LEVELS):
        def inject(x,config,drop,zero):
            packet(c,k,f)(x,config,drop,zero)
            x[b['up']+1:,4]-=PATH
            x[t:t+5,7:10]=[np.cos(angle)*10*level,np.sin(angle)*10*level,0.]
        y,z,u,s,x,seg,off=lab.simulate(c,'test',length=1075,extra=inject)
        assert first(u[:,0]==6)==b['up']
        assert first(u[:,1]==3)<0
        if not level:
            original=lab.simulate(c,'test',length=1075,extra=packet(c,k,f))[0]
            assert sha(original.tobytes())==b['hash']
            assert np.array_equal(original[:b['walk']],y[:b['walk']])
            prefix=sha(y[:t].tobytes())
        assert sha(y[:t].tobytes())==prefix
        locked=first(u[:,1]==5)
        if locked>=0:assert ((y[locked:,15].astype(int)&16)>0).all()
        rows.append(dict(level=level,fall=bool(((z[b['up']:,:,9]<.07)|(z[b['up']:,:,10]<2**-.5)).any()),
          active=bool(u[t-1,1]==2),at=t,locked=locked>=0,hash=sha(y.tobytes()),prefix=prefix))
    return c,k,rows
def main(name):
    src=restore()
    jobs=[job for job in read(name+'_task') if job[3]['test']['walk']>=0]
    ref={(c[0],r['level']):r for c,k,a in read(name+'_aftershock') for r in a if r['stage']=='moving'}
    dst=OUT/(name+'_blocked');dst.mkdir(exist_ok=False)
    (dst/'design.json').write_text(dump(dict(source=sha(src.encode()),tasks=len(jobs),levels=[0.,*LEVELS])))
    stats=defaultdict(Counter)
    with ProcessPoolExecutor(6,initializer=init_hold,initargs=(src,)) as pool,gzip.open(dst/'pairs.jsonl.gz','xb') as out:
        for c,k,rows in pool.map(blocked,jobs,chunksize=2):
            out.write((dump([c,k,rows])+'\n').encode())
            for a in rows:
                q=a['level']
                if q:
                    z=ref[c[0],q];assert a['at']==z['at']
                    go=z['fell']
                else:go=False
                stats[q].update(n=1,active=a['active'],held=a['fall'],locked=a['locked'],nominal=go,
                  held_only=a['fall'] and not go,nominal_only=go and not a['fall'])
    print(stats)
    (dst/'end.json').write_text(dump(dict(summary=stats,episodes=len(jobs)*4,sha256=sha((dst/'pairs.jsonl.gz').read_bytes()))))
if __name__=='__main__':main(sys.argv[1])
