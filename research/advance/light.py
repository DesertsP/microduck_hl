"""Second development screen of rare light-push failures on unseen seeds."""
from .campaign import *
def profile(start=91500000,n=4320):
    assert 91000000<=start and start+n<92000000
    return [(*c[:5],w,c[6]) for c in grid(start,n,[.14,.24],False) if c[1] in TASKS[1:-1] for w in WAVES]
def screen(tags,workers=4):
    root=STORE/'light';root.mkdir(exist_ok=True)
    a=profile()
    for name in tags:
        source=(STORE/'stage'/name/'source.c').read_bytes().decode()
        actors=['base','execution'] if name=='control' else ['test']
        suite.execute('light/'+name,a,actors,['full'],workers,source)
def stats():
    a=profile()
    for p in sorted((STORE/'light').iterdir()):
        if not (p/'end.json').is_file():continue
        rows=load(p)
        assert all(tuple(c)==b for (c,r),b in zip(rows,a,strict=True))
        for k in rows[0][1]:
            b=[c for c,r in rows if r[k]['fall']]
            print(p.name,k,[sum(c[-1]==j for c in b) for j in [.14,.24]],len(set(c[0] for c in b)),sum(r[k]['success'] for _,r in rows),[c for c in b if c[-1]==.14][:3])
if __name__=='__main__':screen(sys.argv[1:])
