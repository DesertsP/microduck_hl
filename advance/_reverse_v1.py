"""Exploratory, frozen-policy replication after inspecting the primary weak cases.
No new coefficients, no reuse of primary machines and no change to the gate.
"""
from .totals import *
from .verify import records
from .reward import motion,signals
from collections import defaultdict
ROOT_R=DIR/'reverse'
INTENSITY=[.10,.14,.18,.21,.24,.27,.30,.34,.44,.54,.68,.84,1.,1.2]
def design():
    # Rotate the task balance into a full factorial of floors and 8 horizontal headings.
    for i in range(1728):
        rng=np.random.default_rng([92600000,i,401])
        seed=92600000+i
        t=int(rng.integers(90,166))
        d=(i//6)%8
        if i//48%3 and rng.random()<.4:d+=8*int(rng.integers(1,3))
        yield (seed,'back',FLOORS[i%6],t,d)
def init(src):
    global world
    world=Lab(True,True,False,src)
def sample(c,key):
    y,z,aux,s,x,seg,off=d=world.simulate(c,key)
    r=score(c,d)
    t=c[3]
    pre=motion(y,t-21,t-1,COMMANDS['back'])
    tilt,yaw=angles(y)
    side=support(y)
    live=min(k for k in (r['at'],r['at5']//4,r['refuse'],350) if k>=0)
    indices=np.flatnonzero(side[:live])
    transitions=indices[1:][np.diff(side[indices])!=0]
    ts=transitions[transitions>=t]
    q=ts[:3]

    torque=signals(y,t+15,t+30) if live>=t+30 else None
    good=(tilt<8)&(np.linalg.norm(y[:,16:19],axis=1)<3.5)
    calm=first(np.convolve(good[off:live].astype(int),np.ones(25),mode='valid')==25) if live>=off+25 else -1

    braking=bool(r['fall'] and min(i for i in (r['at']*4,r['at5']) if i>=0)>=1000)
    return dict(hash=r['hash'],prefix=r['prefix'],fall=r['fall'],at=r['at'],at5=r['at5'],
        limit='limit' in r['hard'],hard=bool(r['hard']),success=r['success'],phase=r['phase'],
        tilt=r['tilt'],slip=r['slip'],refused=r['refuse']>=0,progress=pre['gain'],
        yaw400=pre['actual'][2],yaw=round(float(yaw[t-1]-yaw[49]),5),
        gap23=int((q[2]-q[1])*20) if len(q)==3 else None,
        switches=len(ts),calm_live=calm>=0,braking=braking,
        rate=torque['rate'] if torque else None,loaded=round(1000*torque['slip'],3) if torque else None)
def one_machine(c0):
    rows=[]
    for level in [0.]+INTENSITY:
        for wave in WAVES if level else ['hit']:
            c=(*c0,wave,level)
            rec=[sample(c,key) for key in KEYS]
            if rows:assert all(a['prefix']==b['prefix'] for a,b in zip(rows[0][1],rec))
            rows.append((c,rec))
    return rows
def run(workers):
    src=locked()
    ROOT_R.mkdir(exist_ok=True)
    spec=list(design())
    cfg=metadata(src)
    cfg.update(actors=KEYS,waves=WAVES,levels=INTENSITY,identities=spec,
        analysis=sha(Path(__file__).read_bytes().replace(b'\r\n',b'\n')))
    if not (ROOT_R/'design.json').exists():(ROOT_R/'design.json').write_text(dump(cfg))
    else:assert json.loads((ROOT_R/'design.json').read_bytes())==json.loads(dump(cfg))
    with ProcessPoolExecutor(workers,initializer=init,initargs=(src,)) as pool:
        for i in range(6):
            folder=ROOT_R/f'part{i}'
            if (folder/'end.json').exists():
                assert sum(1 for _ in records(folder))==288*43
                continue
            folder.mkdir()
            st=time.time()
            with gzip.open(folder/'pairs.jsonl.gz','xb',compresslevel=3) as f:
                for j,rows in enumerate(pool.map(one_machine,spec[288*i:288*(i+1)],chunksize=1),1):
                    for x in rows:f.write((dump(x)+'\n').encode())
                    if j%48==0:print(i,j,round(time.time()-st),flush=True)
            end=dict(n=j*43,episodes=j*129,seconds=round(time.time()-st,2),sha256=sha((folder/'pairs.jsonl.gz').read_bytes()))
            (folder/'end.json').write_text(dump(end));print(end,flush=True)
def report():
    design_meta=json.loads((ROOT_R/'design.json').read_bytes())
    assert design_meta['controller']==sha(locked().encode()) and design_meta['execution']==HASH
    data=defaultdict(list);groups=defaultdict(list);weak=[]
    nominal={}
    for part in range(6):
        for c,v in records(ROOT_R/f'part{part}'):
            data[c[-1]].append((c,v))
            if not c[-1]:nominal[c[0]]=v
            else:groups[c[0],c[5]].append((c,v))
    assert len(nominal)==1728 and len(groups)==5184
    out=[]
    for level,g in data.items():
        assert len(g)==(5184 if level else 1728)
        for i,k in enumerate(KEYS):
            z=[v[i] for c,v in g];f=[r for r in z if r['fall']]
            gaps=[r['gap23'] for r in z if r['gap23'] is not None]
            pair=paired(g,2)
            row=dict(Ns=level,actor=k,n=len(g),falls=len(f),unique=len(set(c[0] for c,v in g if v[i]['fall'])),
                clean_also=sum(nominal[c[0]][i]['fall'] and v[i]['fall'] for c,v in g),
                brake=sum(r['braking'] for r in f),short_calm=sum(r['calm_live'] for r in f),
                success=sum(r['success'] for r in z),limit=sum(r['limit'] for r in z),
                hard=sum(r['hard'] for r in z),refused=sum(r['refused'] for r in z),
                gain=median([r['progress'] for r in z]),abs_yaw=median([abs(r['yaw400']) for r in z]),
                slip=median([r['slip'] for r in z]),switch_n=len(gaps),gap_median=median(gaps))
            row.update({kk:vv if i==1 else None for kk,vv in pair.items()})
            out.append(row)
        print(level,[a['falls'] for a in out[-3:]],[a['success'] for a in out[-3:]])
    writecsv(ROOT_R/'summary.csv',out)
    for key,rows in groups.items():
        assert [c[-1] for c,v in rows]==INTENSITY
        for j,(c,g) in enumerate(rows):
            if c[-1] not in [.14,.24]:continue
            for i,k in enumerate(KEYS):
                a=g[i]
                if not a['fall']:continue
                later=next(((case[-1],v[i]) for case,v in rows[j+1:] if not v[i]['fall']),None)
                weak.append(dict(seed=c[0],actor=k,wave=c[5],Ns=c[-1],fall_nominal=nominal[c[0]][i]['fall'],
                    brake=a['braking'],calm=a['calm_live'],progress=a['progress'],yaw=a['yaw400'],
                    gap=a['gap23'],rate=a['rate'],loaded=a['loaded'],next_safe=later[0] if later else None,
                    next_passed=later[1]['success'] if later else None))
    writecsv(ROOT_R/'weak.csv',weak)
if __name__=='__main__':
    if len(sys.argv)>1:run(int(sys.argv[1]))
    report()
