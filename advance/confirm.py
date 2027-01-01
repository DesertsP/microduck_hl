"""Final development reseed. Independent of the held-out evaluation."""
from .campaign import *
def coverage():
    return [(*c[:5],w,c[-1]) for c in grid(91700000,2592,[0.]+LEVELS)
            if c[1] in TASKS[1:-1] for w in (WAVES if c[-1] in (.14,.24,.34) else (c[5],))]
def run(names,workers):
    cases=coverage()
    folder=STORE/'confirm'
    folder.mkdir(exist_ok=True)
    for name in names:
        src=(STORE/'stage'/name/'source.c').read_bytes()
        assert sha(src)==json.loads((STORE/'stage'/name/'design.json').read_bytes())['source']
        keys=['base','execution'] if name=='control' else ['test']
        suite.execute('confirm/'+name,cases,keys,['full'],workers,src.decode())
        summary(folder/name,cases)
def summary(p,cases):
    rows=load(p)
    assert all(tuple(c)==s for (c,g),s in zip(rows,cases,strict=True))
    for k in rows[0][1]:
        z=[sum(r[k]['fall'] for c,r in rows if c[-1]==j) for j in [0.]+LEVELS]
        print(p.name,k,z,sum(z[1:]),sum(r[k]['success'] for c,r in rows if c[-1]),flush=True)
if __name__=='__main__':run(sys.argv[2:],int(sys.argv[1]))
