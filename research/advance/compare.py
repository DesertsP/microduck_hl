from .search import *
def paired(rows,groups):
    out=[]
    for g in groups:
        mask=[i for i,(c,r) in enumerate(rows) if c[-1]==g and c[1] in TASKS[1:-1]]
        out.append(mask)
    return out
def stats(path):
    folder=STORE/path
    trial=json.loads((folder/'trials.json').read_text())
    dev={tuple(c):r for c,r in suite.read(trial['bench'])}
    refs=[(c,dev[tuple(c)]) for c in trial['cases']]
    levels=sorted(set(c[-1] for c,r in refs))
    groups=paired(refs,levels)
    print('levels',levels,'paired',[len(ix) for ix in groups])
    labels=['base','execution']
    def line(name,data):
        falls=np.array([r['fall'] for r in data])
        score=[int(falls[ix].sum()) for ix in groups]
        passed=sum(r['success'] for r in data)
        gain=[]
        steps=[]
        if 'motion' in data[0] and levels[0]==0:
            for t in TASKS[1:-1]:
                sub=[data[i]['motion'] for i in groups[0] if refs[i][0][1]==t]
                if not sub:continue
                gain.append(int(np.median([next(x for x in reversed(r['gain']) if x is not None) for r in sub])*100))
                steps.append(int(np.median([r['steps'] for r in sub])))
        print(name,score,passed,gain,steps)
    for label in labels:line(label,[r['full_'+label] for c,r in refs])
    for i,(m,k) in enumerate(trial['configs']):
        f=folder/f'{i}.gz'
        if not f.is_file():break
        line(str(i)+m+('A' if k[0] else 'B'),list(map(json.loads,gzip.open(f))))
if __name__=='__main__':stats(sys.argv[1])
