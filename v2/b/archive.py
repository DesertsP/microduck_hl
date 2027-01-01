"""Append-only evidence and counts. Python -m v2.b.archive NAME [NAME ...]."""
from pathlib import Path
from datetime import datetime,timezone
import csv,gzip,json,hashlib,io,sys,os
from collections import Counter
from .probe import data,TRAIN,OUT,key
from .screen import changes
from .policy import HERE
def sha(b):return hashlib.sha256(b).hexdigest()
D=HERE/'evidence'
INDEX=HERE/'index.csv'
def create(path,payload):
    if path.exists():
        if path.read_bytes()!=payload:raise RuntimeError('immutable '+str(path))
        return
    with path.open('xb') as f:f.write(payload)

def reduce(label):
    p=OUT/label
    end=json.loads((p/'complete.json').read_text())
    d=json.loads((p/'design.json').read_text())
    rows=data(p)
    assert len(rows)==end['n'] and sha((p/'stats.jsonl').read_bytes())==end['sha256']
    table=D/label;table.mkdir(exist_ok=True,parents=True)
    create(table/'design.json',(p/'design.json').read_bytes())
    info={}
    mode='screen' if 'variants' in d else 'probe' if 'model' in d else 'expand'
    if d.get('stage')=='counterexample':
        mode='cases'
        bases={key(r):r for r in rows if r['actor']=='code'}
        cmd=('python -m v2.b.loss COPY '+' '.join(d['args'][1:])) if len(d['args'])>1 else 'python -m v2.b.cases COPY'
        if 'command' in d:cmd=d['command']
        create(table/'matched.jsonl.gz',gzip.compress((p/'stats.jsonl').read_bytes(),mtime=0))
    elif mode=='screen':
        if d.get('pressure'):
            loc=OUT.parent/d['baseline']
            mode='pressure'
        else:
            src=OUT/d['baseline']/'manifest.json'
            loc=Path(json.loads(src.read_text())['source'])
        assert sha((loc/'stats.jsonl').read_bytes())==d['baseline_hash']
        bases={key(r):r for r in data(loc)}
        prog=gzip.decompress((p/'program.c.gz').read_bytes())
        assert sha(prog)==d['source']
        (D/'programs').mkdir(exist_ok=True)
        create(D/'programs'/(d['source'][:16]+'.c.gz'),gzip.compress(prog,compresslevel=9,mtime=0))
        module='pressure' if d.get('pressure') else 'screen'
        cmd='python -m v2.b.'+module+' COPY --archived v2/b/evidence/'+label+' --base '+d['baseline']
        if d['match']:cmd+=' --match '+d['match']
        if d['full']:cmd+=' --full'
        if d.get('nested_parent'):cmd='python -m v2.b.margin '+label[-2:]+' '+d['nested_parent']
        if d.get('serial'):cmd='python -m v2.b.serial COPY '+d['serial']+' '+d['baseline']
    elif d.get('teacher'):
        mode='teacher'
        src=OUT/d['baseline']/'manifest.json'
        loc=Path(json.loads(src.read_text())['source'])
        assert sha((loc/'stats.jsonl').read_bytes())==d['baseline_hash']
        bases={key(r):r for r in data(loc)}
        cmd=f"python -m v2.b.teacher COPY {d['batch']} {d['baseline']} {d['actor']} local/model/policy.onnx {d['workers']}"
    elif mode=='probe':
        bases={key(r):r for r in data()}
        assert sha((TRAIN/'stats.jsonl').read_bytes())==d['baseline']
        cmd='python -m v2.b.probe '+' '.join(d['args']).replace('<local>','local/model/policy.onnx')
    else:
        opts=d['opts']
        cmd=f"python -m v2.b.expand {label} {opts['start']} {opts['n']} --workers {opts['workers']}"
        if d.get('direct'):
            cmd=f"python -m v2.b.fresh {label} {opts['start']} {opts['n']} --workers {opts['workers']}"
        else:
            for key0 in ('tasks','kinds','stress'):cmd+=' --'+key0+' '+' '.join(opts[key0])
    allrows=set()
    bad={}
    for row in rows:
        tag=row['actor'] if mode!='probe' else 'd{delay}_n{duration}_m{mode}'.format(**row)
        case=key(row)
        if (tag,case) in allrows:raise ValueError('duplicate')
        allrows.add((tag,case))
        c=Counter(n=1,passed=int(row['success']),fall=int(row['fall']),hard=int(bool(row['hard'])))
        if mode!='expand':
            base=bases[case]; diff=changes(base,row);c.update(diff)
            c.update(refpass=int(base['success']),reffall=int(base['fall']))
            causes=sorted(set(row['hard'])-set(base['hard']))
            if causes:bad.setdefault(tag,[]).append([*case,causes,row['first_trigger'],row['trajectory']])
        for k in ('all',row['kind']):
            info.setdefault(tag,{}).setdefault(k,Counter()).update(c)
    cases={case for tag,case in allrows}
    start=d.get('launched_at',d.get('started',d.get('start')))
    summ=dict(mode=mode,counts=info,newhard=bad)
    create(table/'counts.json.gz',gzip.compress(json.dumps(summ,sort_keys=True,separators=(',',':')).encode(),mtime=0))
    create(table/'complete.json',json.dumps({k:v for k,v in end.items() if k!='totals'},indent=1).encode())
    manifest=dict(batch=label,stage=mode,start_utc=datetime.fromtimestamp(start,timezone.utc).isoformat(),seconds=round(end['seconds'],2),head_at_start=d.get('head','not logged'),source_sha256=d.get('source',''),screen_sha256=d.get('script',''),baseline=d.get('baseline','q09'),machines=len({x[0] for x in cases}),variants=len(info),case_union=len(cases),cases_screened=end.get('total_cases',''),simulated=len(rows),stats_sha256=end['sha256'],path='evidence/'+label,command=cmd)
    if INDEX.exists():
        with INDEX.open(encoding='utf8') as f:
            if label in {r['batch'] for r in csv.DictReader(f)}:return
    with INDEX.open('a',encoding='utf8',newline='') as f:
        dw=csv.DictWriter(f,fieldnames=list(manifest),lineterminator='\n')
        if f.tell()==0:dw.writeheader()
        dw.writerow(manifest)
    print(label,len(rows))
if __name__=='__main__':
    for label in sys.argv[1:]:reduce(label)
