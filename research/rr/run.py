"""Independent closed-loop Q09 pairs. No V2 results used as test samples."""
import os
for key in ("OMP_NUM_THREADS","OPENBLAS_NUM_THREADS","MKL_NUM_THREADS"):
    os.environ[key]="1"
import gzip, json, sys, hashlib, time
from collections import Counter,defaultdict
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path
from v2.regress.audit import dump,check_row
from rr.controller import walk, HERE, make, source, native
from v2.regress.harness import schedule

def init(gains,c):
    global lab
    lab=make(gains,c)

def job(case):
    rows=[]
    for actor in ('code','candidate'):
        r,y=lab.run(case,actor)
        check_row(case,actor,r)
        if case[0]=='rise':
            r['prefix']=hashlib.sha256(y[:r['rise_start']+24]).hexdigest()
        rows.append(r)
    return case,rows

def audit(records):
    totals=defaultdict(Counter)
    veto=[]
    for c,(a,b) in records:
        for k in ('lag','imu','surface','drop_schedule','vel_lag','voltage','drop_coeff','total_mass','friction'):
            if a[k]!=b[k]:raise ValueError(k)
        same=a['trajectory']==b['trajectory']
        issues=list(set(b['hard']+b['audit_hard'])-set(a['hard']+a['audit_hard']))
        if c[0]=='rise':
            if a['prefix']!=b['prefix'] or a['start_hash']!=b['start_hash']:raise ValueError('seat prefix')
            if not b['active'] and not same:raise ValueError('inactive skill changed')
        elif not b['trigger'] and not same:raise ValueError('inactive walk changed')
        for key in ('walk_jump','jump'):
            if b[key]>max(.3900002,a[key]+1e-7):issues.append(key)
        protected=a['kind']=='wood' and a['success']
        if protected and not same:issues.append('wood_changed')
        if issues:veto.append([c,issues])
        for tag in (c[0],c[0]+'/'+a['kind']):
            totals[tag].update(n=1,changed=int(not same),protected=int(protected),
                qpass=int(a['success']),passed=int(b['success']),qfall=int(a['fall']),fall=int(b['fall']),
                gained=int(b['success'] and not a['success']),lost=int(a['success'] and not b['success']),
                saved=int(a['fall'] and b['success']),newfall=int(b['fall'] and not a['fall']),
                qcross=int(a.get('cross_complete',False)),cross=int(b.get('cross_complete',False)))
    for key,t in totals.items():
        if t['passed']<t['qpass'] or t['cross']<t['qcross']:veto.append([key,'decline'])
    return dict(totals=totals,veto=veto)

def run():
    name,start,count,panel,workers=sys.argv[1:]
    native.verify()
    path=HERE/'evidence'/name
    path.mkdir(parents=True,exist_ok=False)
    config=json.loads((HERE/'config.json').read_bytes())
    k=config['rise']
    c=walk(*config['walk'])
    cases=list(schedule(int(start),int(count),panel))
    if panel=='reverse' and name.startswith('dev'):
        cases=[t for t in cases if t[2] in (21,25,30,34,'returnLight','jitter')]
    assert len(set(cases))==len(cases)
    manifest=dict(config=config,sha256={n:hashlib.sha256(s.encode()).hexdigest() for n,s in [('walk',c),('seat',source(k))]},cases=cases)
    (path/'design.json').write_bytes(dump(manifest))
    t=time.time()
    with gzip.open(path/'pairs.jsonl.gz','xb') as f, ProcessPoolExecutor(int(workers),initializer=init,initargs=(k,c)) as p:
        for i,r in enumerate(p.map(job,cases,chunksize=4),1):
            f.write(dump(r))
            if i%200==0:print(name,i,len(cases),round(time.time()-t),flush=True)
    with gzip.open(path/'pairs.jsonl.gz') as f:
        records=list(map(json.loads,f))
    assert [tuple(r[0]) for r in records]==cases
    report=audit(records)
    (path/'summary.json').write_text(json.dumps(report,indent=2))
    print(report,flush=True)
if __name__=='__main__':run()

