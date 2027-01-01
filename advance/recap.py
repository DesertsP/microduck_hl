from .report import *
from concurrent.futures import ProcessPoolExecutor
def line(job):
    f,key=job
    out=STORE/'counts'/f'{f.name}-{key}.json'
    meta=json.loads((f/'end.json').read_text())
    if out.is_file():
        row=json.loads(out.read_text())
        if row['sha']==meta['sha256']:return row
    pairs=load(f)
    rows=[(c,r['full_'+key]) for c,r in pairs if c[1] in TASKS[1:-1]]
    clean=[r for c,r in rows if c[-1]==0]
    force=[r for c,r in rows if c[-1]>0]
    counts=[sum(r['fall'] for c,r in rows if c[-1]==v) for v in LEVELS]
    def med(k):return round(float(np.median(k)),3)
    gains=[med([r['whole']['gain'] for c,r in rows if c[1]==t and not c[-1]]) for t in TASKS[1:-1]]
    row=dict(tag=f.name if key=='test' else key,sha=meta['sha256'],n=len(force),zero=sum(r['fall'] for r in clean),
        clean=sum(r['success'] for r in clean),falls=sum(counts),levels=counts,passed=sum(r['success'] for r in force),
        hard=sum(bool(r['hard']) for r in force),limit=sum('limit' in r['hard'] for r in force),
        percent=round(100*sum(r['sat'] for r in force)/sum(r['span'] for r in force),3),
        gain=gains,slip=med([r['slip'] for r in force]),peak=np.round(np.percentile([r['peaks'][:3] for r in force],95,axis=0),3).tolist())
    out.write_text(dump(row))
    return row
def report(path='audit'):
    p=STORE/path
    (STORE/'counts').mkdir(exist_ok=True)
    tasks=[(p/'control',k) for k in ['execution','base']]+[(q,'test') for q in p.iterdir() if q.name!='control' and (q/'end.json').is_file()]
    rows=[line(t) for t in tasks]
    for r in rows:
        d=np.array(r['levels'])-rows[0]['levels']
        r.update(worst=max(0,int(d.max())),positive=int(d.clip(0).sum()),met=int(sum(d<=0)))
    return sorted(rows,key=lambda r:(r['worst'],r['positive'],r['zero'],-r['passed'],r['falls']))
if __name__=='__main__':
    for r in report():
        print(*(r[k] for k in ('tag','met','worst','zero','falls','passed','percent','levels')),flush=True)
