from .relaunch import *
from . import relaunch as rel
def sample():
    rng=np.random.default_rng(6483)
    for i in range(54):
        yield np.round(rng.uniform([4.,65.,.05,.34,.34,.25,1.4,.025,.15,.04],
            [12.,260.,.37,.76,.73,.62,4.8,.36,1.,.43]),5).tolist()
def select(tag='return2'):
    folder=STORE/tag
    meta=json.loads((folder/'trials.json').read_text())
    groups=[]
    for i,g in enumerate(meta['configs']):
        data=list(map(json.loads,gzip.open(folder/f'{i}.gz')))
        groups.append(data)
    def best(index):
        subset=[j for j,(c,k,r) in enumerate(meta['jobs']) if (7 if k==2 else TASKS[1:-1].index(c[1])) in index]
        def metric(i):
            rows=[groups[i][j] for j in subset]
            return (sum(r['relapse']>=0 for r in rows),-sum(r['dual'] for r in rows),
                    -sum(min(.6,r['motion']['gain']) for r in rows))
        i=min(range(len(groups)),key=metric)
        return i,metric(i),meta['configs'][i]
    print('overall',best(range(8)))
    for indices in [[0,1],[2],[3,4],[5,6],[7]]:
        print(indices,best(indices))
if __name__=='__main__':
    rel.candidates=sample
    test('return2',4)
    select()
