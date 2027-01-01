from .search import *
from . import race as api
def configurations(model='s2_3'):
    configs=[]
    for flags in [(0,0,0),(1,0,0),(0,1,0),(0,0,1),(1,1,1)]:
        m,k=start(model)
        k[30:33]=flags
        configs.append((m,k))
    return configs
def run_c(job):
    case,cfg=job
    r=api.run(job)
    # repeat from the same initial state only if detailed stream is needed
    return r
def table(path):
    folder=STORE/path
    cases=json.loads((folder/'trials.json').read_text())['cases']
    rows=[list(map(json.loads,gzip.open(folder/f'{i}.gz'))) for i in range(5)]
    for level in sorted(set(c[-1] for c in cases)):
        for phase in ['all','left','right','transfer','both']:
            ix=[j for j,c in enumerate(cases) if c[-1]==level and (phase=='all' or rows[0][j]['phase']==phase)]
            if not ix:continue
            print(level,phase,len(ix))
            for i,g in enumerate(rows):
                fall=sum(g[j]['fall'] for j in ix)
                save=sum(rows[0][j]['fall'] and not g[j]['fall'] for j in ix)
                new=sum(not rows[0][j]['fall'] and g[j]['fall'] for j in ix)
                ok=[j for j in ix if not g[j]['fall'] and not rows[0][j]['fall']]
                signal=[[g[j]['motion']['steps'],g[j]['slip'],g[j]['load_ms']] for j in ok]
                print(i,fall,save,new,len(ok),np.round(np.median(signal,0),2),sum(g[j]['load_ms']<0 for j in ix))
if __name__=='__main__':
    race('phase2',configurations(),(0.,.44),5)
    table('phase2')

