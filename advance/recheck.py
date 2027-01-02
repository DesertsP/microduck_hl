"""Fresh process pools, reverse the order of machines and policies, compare every record."""
from .verify import *
from .gate import regress
def run(n):
    src=locked()
    verify(False)
    stamp=now()
    result={}
    def save(key,episodes):
        result[key]=int(episodes)
        print(key,episodes,now(),flush=True)
        (DIR/'results/recheck.json').write_text(dump(dict(start=stamp,updated=now(),complete=len(result)==17,
                  source=sha(src.encode()),workers=n,verified_episodes=result)))
    actors=['execution','test','base']
    for mode in ('walk','full'):
        with ProcessPoolExecutor(n,initializer=measurement.init_world,initargs=(src,actors,[mode])) as pool:
            for i in reversed(range(6)):
                folder=RESULT/(mode+str(i))
                rows=list(records(folder))[::-1]
                jobs=((tuple(c),actors,[mode]) for c,r in rows)
                for expected,actual in zip(rows,pool.map(measurement.evaluate,jobs,chunksize=5),strict=True):
                    c,r=actual
                    if tuple(expected[0])!=c or r!=expected[1]:raise RuntimeError((mode,c))
                save(folder.name,len(rows)*3)
                del rows
    with ProcessPoolExecutor(n,initializer=setup,initargs=(src,)) as pool:
        for tag,fn,scale in [('stop',cancel,1),('again',second,3),('fault',recover,2),('recover',recover,2)]:
            folder=RESULT/'service'/tag
            jobs=json.loads((folder/'design.json').read_bytes())['jobs'][::-1]
            rows=list(records(folder))[::-1]
            for expected,actual in zip(rows,pool.map(fn,jobs,chunksize=2),strict=True):
                if expected!=json.loads(dump(actual)):raise RuntimeError((tag,expected[0]))
            save(tag,len(jobs)*scale)
    folder=RESULT/'legacy'
    jobs=json.loads((folder/'design.json').read_bytes())['cases'][::-1]
    rows=list(records(folder))[::-1]
    with ProcessPoolExecutor(n,initializer=regress.init_host,initargs=(src,)) as pool:
        for expected,actual in zip(rows,pool.map(regress.run_host,jobs,chunksize=3),strict=True):
            if expected!=json.loads(dump(actual)):raise RuntimeError(('legacy',expected[0]))
    save('legacy',2*len(jobs))
    print('matched',sum(result.values()),flush=True)
if __name__=='__main__':run(int(sys.argv[1]))
