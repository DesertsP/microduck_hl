from .freeze import *
def begin():
    global lib
    start_score()
    src='#include <string.h>\n#include <math.h>\n#define API __declspec(dllexport)\n'+(root/'chain.c').read_text()
    lib=ct.CDLL(str(native.compile_text('chain',src)))
    lib.bind_chain.argtypes=[ct.c_void_p]*3+[ct.c_int];lib.bind_chain.restype=None
    lib.report_chain.argtypes=[ct.c_int]
    j.lab.policies['test']=lib.sequence
def episode(c,k,dwell,tag):
    setp(k);k=extend(k)
    v=params.copy()
    for i in [4,5,6,7,36,37,38]:v[i]*=1.+k[29]
    if k[41] or k[42]:v[12]=0.;v[25]=1.
    par=np.array(v+k,'d')
    b.H.lib.set_br(par.ctypes.data)
    lib.bind_chain(b.H.lib.duck_action,j.lab.dll.task_r,b.H.lib.brake_transfer,dwell)
    sim=j.lab.sims['full']
    speeds=np.empty((1200,3))
    sim.lib.navigator(speeds.ctypes.data,1,1,c[3])
    sim.lib.set_capture(None)
    def inject(x,*args):
        x[50:150,:3]=j.COMMANDS[c[1]]
        x[150:,:3]=0.
        x[580+dwell:,:3]=j.COMMANDS[c[1]]
        x[:,3]=j.HEALTH
        x[c[3]+70:,3]+=j.ENABLE+j.CLEAR
        x[:,4]=j.VALID+1+j.FRESH+j.PATH+j.POSE+j.PLAN+1024
        x[:,5]=42
        x[:,6]=np.arange(1200)+1
        if tag=='cancel':
            x[690:, :3]=0.;x[690,4]+=j.CANCEL
        if tag=='again':x[850:855,7:10]=[2.4,0.,0.]
    y,z,l,state,x,*_=j.lab.simulate(c,'test',length=1200,extra=inject)
    # Commanded low seat violates the walking height test. Retain every
    # tilt crossing, preserve raw events and only suppress height in that window.
    raw=j.outcome((c,1,'live'),'test',y,z,l,speeds)
    done,interrupted,rc=[lib.report_chain(i) for i in range(3)]
    stop=min(380+dwell+42,interrupted-1 if interrupted else 1200)
    ym=y.copy();zm=z.copy()
    if done or interrupted or rc:
        zm[230:stop,:,9]=np.maximum(.07,zm[230:stop,:,9])
        sel=(j.angles(y)[0]<=45)&(np.arange(len(y))>=230)&(np.arange(len(y))<stop)
        ym[sel,15]=ym[sel,15].astype(int)&~2
    r=j.outcome((c,1,'live'),'test',ym,zm,l,speeds)
    event=events((c,1,'live'),r,y,z,l,speeds)
    done,interrupted,rc=[lib.report_chain(i) for i in range(3)]
    return dict(raw=raw['fall'],done=done,interrupted=interrupted,rc=rc,fall=r['fall'],up=r['stable'],served=r['served'],
        replay=int((l[690:,3]>.001).sum()) if tag=='cancel' else 0,relapse=r['relapse'],
        stable_end=r['stable_end'],head_ns=r['head_ns'],last_gain=r['last_gain'],still=r['still'],hash=j.sha(y.tobytes()))
def scenario(seed,n):
    for ix,c in enumerate(j.grid(seed,n,[0.],False)):
        if c[1] not in j.TASKS[1:-1]:continue
        d=[16,39,96][ix%3]
        for phase,imp,tag in [(120,0.,'live'),(128,.32,'live'),(184,.32,'again'),(170,.44,'cancel'),(184,.84,'live')]:
            yield (c[:3]+(380+d+phase,4*(ix%2),'hit',imp),d,tag)
def row(v):
    job,k=v
    c,d,t=job
    return job,[episode(c,w,d,t)for w in [SOFT,k]]
if __name__=='__main__':
    if sys.argv[1]=='pilot':
        begin()
        for i,job in enumerate(scenario(111970000,4)):
            print(row((job,anchor()))[1][1])
    else:
        k=verify()
        sys.path.insert(0,str(root.parent))
        with ProcessPoolExecutor(12,initializer=begin)as pool,gzip.open(archive/'chain.gz','xt')as f:
            for res in pool.map(row,[(t,k)for t in scenario(113060000,432)],chunksize=3):
                f.write(json.dumps(res,default=float)+'\n')

