"""Offline simulator interventions. Controller never receives branch time or nominal targets."""
from .gate import *
from .totals import writecsv,median
from impulse import world
WINDOWS=[('hip_early',0,5),('hip_mid',5,15),('hip_late',15,30),('hip_all',0,30),
         ('neck',0,15),('ankle',0,15),('leg',0,15),('leg_next',15,30)]
MASKS={'hip':[2,3,11,12],'neck':[5,6,7,8],'ankle':[4,13],'leg':[0,1,2,3,4,9,10,11,12,13]}
def fork_engine():
    call='int refused=act(par,state,obs,o+50);'
    src=engine()
    assert src.count(call)==1
    src=src.replace('API int rollout(','''static const double*nominal;
static int lo_t,hi_t,axes;
API void set_window(const double*q,int a,int b,int mask){nominal=q;lo_t=a;hi_t=b;axes=mask;}
API int rollout(''')
    return src.replace(call,call+'''
    if(!refused && t>=lo_t && t<hi_t){
        for(int a=0;a<14;a++)if((1<<a)&axes)o[50+a]=nominal[14*t+a];
    }''')
def init(src):
    global sim,set_win
    world.engine=fork_engine
    try:sim=Lab(True,True,False,src)
    finally:world.engine=engine
    set_win=sim.sims['full'].lib.set_window
    set_win.argtypes=[ct.c_void_p]+[ct.c_int]*3
    set_win.restype=None
def run_one(job):
    c,key=job
    assert 91000000<=c[0]<92000000
    set_win(None,0,0,0)
    t=c[3]
    free=sim.simulate((*c[:-1],0.),key)
    u=np.ascontiguousarray(free[0][:,50:64],dtype=float)
    score0=score(c,free)
    force=sim.simulate(c,key)
    ref=measurement.measure(c,force)
    ok=not score0['fall'] and score0['refuse']<0
    assert ref['prefix']==score0['prefix']
    out={'unmodified':ref}
    for label,a,b in WINDOWS:
        mask=sum(1<<i for i in MASKS[label.split('_')[0]])
        set_win(u.ctypes.data,t+a,t+b,mask)
        d=sim.simulate(c,key)
        assert np.array_equal(d[0][:t+a],force[0][:t+a])
        out[label]=measurement.measure(c,d)
    set_win(None,0,0,0)
    return c,key,ok,score0['hash'],out
def schedule():
    # One of three waveforms per machine and level. 336 x 3 motion cases.
    return [c for c in grid(91300000,432,[.44,.68,.84],False) if c[1] in TASKS[1:-1]]
def run(name,workers):
    stage=STORE/'stage'/name
    src=(stage/'source.c').read_bytes().decode()
    actors=['base','test','execution']
    cases=schedule()
    jobs=[(c,k) for c in cases for k in actors]
    folder=STORE/('fork_'+name);folder.mkdir()
    spec=metadata(src)
    spec.update(fork=sha(fork_engine().encode()),windows=WINDOWS,masks=MASKS,cases=cases)
    (folder/'design.json').write_text(dump(spec))
    init(src)
    st=time.time()
    with ProcessPoolExecutor(workers,initializer=init,initargs=(src,)) as pool,gzip.open(folder/'pairs.jsonl.gz','xb',compresslevel=2) as f:
        for i,item in enumerate(pool.map(run_one,jobs,chunksize=1),1):
            f.write((dump(item)+'\n').encode())
            if i%300==0:print(i,len(jobs),round(time.time()-st),flush=True)
    (folder/'end.json').write_text(dump(dict(n=i,seconds=time.time()-st,sha256=sha((folder/'pairs.jsonl.gz').read_bytes()))))
def verify(name):
    rows=load(STORE/('fork_'+name))
    cases=schedule()
    ref={}
    for tag in ['control',name]:
        for c,g in load(STORE/'stage'/tag):
            if c[0]<91300432:
                for k,r in g.items():ref[(tuple(c),k[5:])]=r['hash']
    valid={};data={};out=[]
    for c,k,ok,clean,z in rows:
        c=tuple(c)
        assert ref[c,k]==z['unmodified']['hash']
        assert ref[(*c[:-1],0.),k]==clean
        data[c,k]=z;valid[c,k]=ok
    for key in ('base','test','execution'):
        for j in [None,.44,.68,.84]:
            for subset in ['all','clean','common']:
                a=[c for c in cases if (not j or c[-1]==j) and
                    (subset=='all' or (valid[c,key] if subset=='clean' else all(valid[c,l] for l in ('base','test','execution'))))]
                for branch in ['unmodified']+[z[0] for z in WINDOWS]:
                    z=[(data[c,key]['unmodified'],data[c,key][branch]) for c in a]
                    out.append(dict(actor=key,level=j or 'all',subset=subset,window=branch,n=len(a),
                        falls=sum(r['fall'] for q,r in z),saved=sum(q['fall'] and not r['fall'] for q,r in z),
                        extra=sum(r['fall'] and not q['fall'] for q,r in z),passed=sum(r['success'] for q,r in z),
                        slip=median([r['slip'] for q,r in z]),peak=median([r['peaks'][0] for q,r in z],95)))
    for row in out:
        if row['subset']=='all' and row['level']=='all':print(*row.values())
    writecsv(DIR/('fork_'+name+'.csv'),out)
if __name__=='__main__':
    run(sys.argv[1],int(sys.argv[2]))
    verify(sys.argv[1])
