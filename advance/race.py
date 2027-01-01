from .fit import *
import impulse.suite as suite
suite.OUT=STORE
def source():
    return restore().replace('API int candidate(', 'static int last_r(').replace('static int landing_r(', (DIR/'balance.c').read_text(encoding='utf-8-sig')+'\nstatic int landing_r(')
def config(model='b1',route=0,speed=1.,h=6,temp=2.,trigger=.125,brake=0.,**kw):
    k=[float(route),h,temp,speed,.5,.7,trigger,.045,.96,brake]+[0.]*54
    for i,v in kw.items():k[int(i[1:])]=v
    return model,k
def init(src):
    global lab,bank
    bank={}
    lab=Lab(False,walk=False,source=src)
    lab.dll.set_b.argtypes=[ct.c_int,ct.c_void_p,ct.c_void_p]
    lab.dll.set_b.restype=None
def run(job):
    case,(model,k)=job
    if model not in bank:bank[model]=readfit(model)
    n,b=bank[model]
    knob=np.array(k,float)
    lab.dll.set_b(n,b.ctypes.data,knob.ctypes.data)
    d=lab.simulate(case,'test')
    y=d[0]
    r=score(case,d)
    t=case[3]
    side=support(y)
    other=side[t:]!=side[t-1]
    i=first(other & (side[t:]!=0))
    r['load_ms']=(i+1)*20 if i>=0 else -1
    r['switches']=int(switches(side[t-1:250]))
    if case[1]!='stand':r['motion']=assess_motion(y,d[5])['segments'][0]
    return r
def view(rows):
    a=[(c,r) for c,r in rows if c[1] not in ('stand','stop')]
    levels=sorted(set(c[-1] for c,r in a))
    print('N',len(a),'falls',[(sum(r['fall'] for c,r in a if c[-1]==v)) for v in levels],
          'passed',sum(r['success'] for c,r in a),'hard',sum(bool(r['hard']) for c,r in a),'early',sum(0<=r['at']<c[3] for c,r in a),flush=True)
    if 'motion' in a[0][1] and 0. in levels:
        print('clean median progress, steps',[(t,round(float(np.median([next(g for g in reversed(r['motion']['gain']) if g!=None) for c,r in a if c[1]==t and not c[-1]])),2),int(np.median([r['motion']['steps'] for c,r in a if c[1]==t and not c[-1]]))) for t in TASKS[1:-1]],flush=True)
def race(tag,configs,levels=(0.,.24,.44,.68,1.),workers=9,tasks=TASKS[1:-1],bench='dev'):
    src=source()
    rows=[(c,r) for c,r in suite.read(bench) if c[-1] in levels and c[1] in tasks]
    folder=STORE/tag;folder.mkdir(exist_ok=False)
    (folder/'code.c').write_bytes(src.encode())
    (folder/'trials.json').write_text(dump(dict(configs=configs,cases=[c for c,r in rows],bench=bench,source=sha(src.encode()))))
    for actor in ['base','test','execution']:
        print(actor,end=' ');view([(c,r['full_'+actor]) for c,r in rows])
    start=time.time()
    Lab(source=src)
    with ProcessPoolExecutor(workers,initializer=init,initargs=(src,)) as pool:
        for i,cfg in enumerate(configs):
            data=list(pool.map(run,((c,cfg) for c,r in rows),chunksize=4))
            with gzip.open(folder/f'{i}.gz','xb') as f:
                for row in data:f.write((dump(row)+'\n').encode())
            print(i,cfg[0],round(time.time()-start),end=' ');view(list(zip([c for c,r in rows],data)))
if __name__=='__main__':
    race('first',[config(m,r,v) for r,v in [(0,1.),(1,.45),(0,.45)] for m in ['b1','b2','b3']],(0.,.44,.84))

