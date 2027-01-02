"""Post-lock experiments. Never included in primary outcomes or policy selection."""
from .totals import *
from .verify import records
EXTRA=DIR/'extension'
def light_grid():
    return [(*c[:5],w,c[-1]) for c in grid(92400000,12960,[.14,.24],False)
            if c[1] in TASKS[1:-1] for w in WAVES]
def turn_grid():
    out=[]
    for seed,_,terrain,t,d,_,_ in grid(92500000,1296,[0.],False):
        for direction in [1,-1]:
            name='turnL' if direction>0 else 'turnR'
            heading=8*(d//8)+(direction*(d%8))%8
            for rate in [1.,1.3]:
                for level in [0.,.24,.44,.68,.84,'twice']:
                    out.append(((seed,name,terrain,t,heading,'hit',.44 if level=='twice' else level),rate,level=='twice'))
    return out
def init(src):
    global testbed
    testbed=Lab(True,True,False,src)
def trial(job):
    c,rate,twice=job
    if rate:
        sign=1 if c[1]=='turnL' else -1
        COMMANDS[c[1]]=(.13,-.04*sign,rate*sign)
    def more(x,*args):
        if twice:
            t=c[3]
            x[t+35:t+40,7:10]=x[t:t+5,7:10]*np.array([-1.,-1.,1.])
    rec={}
    for actor in KEYS:
        d=testbed.simulate(c,actor,extra=more)
        if twice:d=(*d[:-1],c[3]+40)
        r=score(c,d)
        y,z=d[:2]
        if rate:
            from .reward import motion
            progress=motion(y,49,249,d[5][0][2])
            r.update(gain=progress['gain'],rotation=round(progress['actual'][2],5),steps4=progress['steps'],
                 first_fall=bool(twice and (0<=r['at5']<4*(c[3]+35) or 0<=r['at']<c[3]+35)))
        rec[actor]=r
    return job,rec
def schedule():
    cases=light_grid()
    assert len(cases)==60480
    for i in range(3):
        yield f'light{i}',[(c,0.,False) for c in cases[20160*i:20160*(i+1)]]
    cases=turn_grid()
    assert len(cases)==31104
    for i in range(2):yield f'turn{i}',cases[15552*i:15552*(i+1)]
def run(workers):
    src=locked()
    EXTRA.mkdir(exist_ok=True)
    init(src)
    with ProcessPoolExecutor(workers,initializer=init,initargs=(src,)) as pool:
        for key,jobs in schedule():
            folder=EXTRA/key
            if (folder/'end.json').exists():
                assert json.loads((folder/'design.json').read_bytes())['jobs']==json.loads(dump(jobs))
                assert sum(1 for _ in records(folder))==len(jobs)
                continue
            folder.mkdir()
            meta=metadata(src)
            meta.update(jobs=jobs,extra=sha(Path(__file__).read_bytes().replace(b'\r\n',b'\n')),actors=KEYS)
            (folder/'design.json').write_text(dump(meta))
            st=time.time()
            with gzip.open(folder/'pairs.jsonl.gz','xb',compresslevel=3) as f:
                for i,r in enumerate(pool.map(trial,jobs,chunksize=4),1):
                    f.write((dump(r)+'\n').encode())
                    if i%2000==0:print(key,i,len(jobs),round(time.time()-st),flush=True)
            end=dict(n=i,episodes=3*i,seconds=round(time.time()-st,2),sha256=sha((folder/'pairs.jsonl.gz').read_bytes()))
            (folder/'end.json').write_text(dump(end))
            print(key,end,flush=True)
def tables():
    src=locked()
    data=defaultdict(list)
    for key,jobs in schedule():
        path=EXTRA/key
        meta=json.loads((path/'design.json').read_bytes())
        assert meta['controller']==sha(src.encode()) and meta['execution']==HASH
        assert meta['extra']==sha(Path(__file__).read_bytes().replace(b'\r\n',b'\n'))
        for job,(logged,r) in zip(jobs,records(path),strict=True):
            assert json.loads(dump(job))==logged
            c,rate,twice=job
            group=c[1] if rate else 'motion'
            data[(group,rate,'twice' if twice else str(c[-1]))].append((c,[r[k] for k in KEYS]))
    out=[]
    for (group,rate,j),g in data.items():
        pairs=paired(g,2)
        for i,actor in enumerate(KEYS):
            s=[a[i] for c,a in g]
            q=dict(task=group,rate=rate,impulse=j,actor=actor,n=len(s),fall=sum(r['fall'] for r in s),
                   machines=len({c[0] for c,a in g if a[i]['fall']}),success=sum(r['success'] for r in s),
                   limit=sum('limit' in r['hard'] for r in s),slip=median([r['slip'] for r in s]),
                   before_second=sum(r['first_fall'] for r in s) if j=='twice' else None,
                   gain=median([r['gain'] for r in s if not r['fall']]) if rate else None)
            q.update({k:v if i==1 else None for k,v in pairs.items()})
            out.append(q)
        print(group,rate,j,[q['fall'] for q in out[-3:]],[q['success'] for q in out[-3:]])
    writecsv(EXTRA/'summary.csv',out)
if __name__=='__main__':
    if len(sys.argv)>1:run(int(sys.argv[1]))
    tables()
