"""One view per named cohort. Keep counts, both directions and denominators."""
from .evaluate import *
import csv
def calc(rows,mask,actor):
    here=[r[actor] for c,r in rows if mask(c)]
    a=[r for r in here if r['span']>0]
    out=dict(n=len(here),fall=sum(r['fall'] for r in here),ok=sum(r['success'] for r in here),
        refuse=sum(r['refuse']>=0 for r in here),limit=sum('limit' in r['hard'] for r in here),
        hard=sum(bool(r['hard']) for r in here),slip=sum('slide' in r['hard'] for r in here),
        sat=sum(r['sat']>0 for r in a),frames=sum(r['span'] for r in a),satFrames=sum(r['sat'] for r in a),
        satRun95=float(np.percentile([r['sat_run'] for r in a],95)),ready=sum(r.get('ready',False) for r in a))
    out['satPct']=round(out['satFrames']/max(1,out['frames'])*100,3)
    return out
def scores(rows,actor):
    core=lambda c:c[1] not in ('stop','stand')
    pushed=lambda c:core(c) and c[-1]>0
    f=[sum(r[actor]['fall'] for c,r in rows if core(c) and c[-1]==v) for v in [0.]+LEVELS]
    z=calc(rows,pushed,actor)
    print(actor,f,z,flush=True)
    print('clean',calc(rows,lambda c:core(c) and c[-1]==0,actor),flush=True)
def study(folder,actors):
    p=STORE/folder
    refs=load(p/'control')
    for k in ('full_base','full_execution'):scores(refs,k)
    for tag in actors:
        if not (p/tag/'end.json').is_file():continue
        data=load(p/tag)
        assert [c for c,r in refs]==[c for c,r in data]
        print(tag,end=' ')
        scores(data,'full_test')
        m=[r['full_test'] for c,r in data if c[1] in TASKS[1:-1] and c[-1]==0]
        print('sat_axes',np.sum([r['sat_axes'] for r in m],0).tolist(),flush=True)
if __name__=='__main__':study(sys.argv[1],sys.argv[2:])

