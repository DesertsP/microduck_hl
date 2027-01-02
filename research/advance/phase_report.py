from .phase import *
import csv
def report(path):
    folder=STORE/path
    trial=json.loads((folder/'trials.json').read_text())
    cases=trial['cases']
    rows=[list(map(json.loads,gzip.open(folder/f'{i}.gz'))) for i in range(len(trial['configs']))]
    out=[]
    for level in sorted(set(c[-1] for c in cases)):
        for phase in ['all','left','right','transfer','both']:
            for task in ['all']+TASKS[1:-1]:
                ix=[j for j,c in enumerate(cases) if c[-1]==level and (phase=='all' or rows[0][j]['phase']==phase) and (task=='all' or c[1]==task)]
                if not ix:continue
                for i,g in enumerate(rows):
                    fall=sum(g[j]['fall'] for j in ix)
                    save=sum(rows[0][j]['fall'] and not g[j]['fall'] for j in ix)
                    new=sum(not rows[0][j]['fall'] and g[j]['fall'] for j in ix)
                    ok=[j for j in ix if all(not u[j]['fall'] for u in rows)]
                    def median(fn,sub=ok):
                        return round(float(np.median([fn(g[j]) for j in sub])),5) if sub else None
                    def actual(r):
                        t=COMMANDS[task]
                        axis=2 if t[2] else 1 if t[1] else 0
                        return r['motion']['actual'][axis]*np.sign(t[axis])
                    load=[j for j in ok if g[j]['load_ms']>=0]
                    out.append(dict(level=level,phase=phase,task=task,candidate=i,n=len(ix),fall=fall,saved=save,new=new,net=save-new,
                      common=len(ok),displacement=median(actual) if task!='all' else None,steps=median(lambda r:r['motion']['steps']),
                      after_switches=median(lambda r:r['switches']),loaded=len(load),ms=median(lambda r:r['load_ms'],load),
                      slip_mm=median(lambda r:r['slip']),successful=sum(g[j]['success'] for j in ix),
                      gain=median(lambda r:next(x for x in reversed(r['motion']['gain']) if x is not None))))
    with (DIR/(path+'.csv')).open('w',newline='') as f:
        w=csv.DictWriter(f,list(out[0]));w.writeheader();w.writerows(out)
    for r in out:
        if r['phase']=='all' and r['task']=='all':print(*r.values())
if __name__=='__main__':report(sys.argv[1])
