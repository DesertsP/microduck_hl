"""Preselection on more fresh development machines. No access to the holdout."""
from .combine import *
from .report import *
from .relaunch import update
def profile():
    # Oversample the weak levels (all waveforms) to observe rare failures.
    a=grid(91200000,1728,[0.]+LEVELS)
    return [(*c[:5],w,c[6]) for c in a if c[1] in TASKS[1:-1] for w in (WAVES if c[-1] in (.14,.24,.34) else (c[5],))]
def read_cfg(tag):
    return json.loads((STORE/'audit'/tag/'config.json').read_text())
def paired(name,cases,cfg,workers=4):
    p=STORE/'qualify'/name
    if (p/'end.json').is_file():return
    src=restore() if cfg is None else build(cfg)
    actors=['base','execution'] if cfg is None else ['test']
    if cfg:print(name,checks(src),flush=True)
    suite.execute('qualify/'+name,cases,actors,['full'],workers,src)
    if cfg:(p/'config.json').write_text(dump(cfg))
def qualify(tags,workers=4):
    activate_guard()
    (STORE/'qualify').mkdir(exist_ok=True)
    cases=profile()
    for tag,cfg in tags:paired(tag,cases,cfg,workers)
def levels(tag,key='test'):
    rows=load(STORE/'qualify'/tag)
    return [sum(r['full_'+key]['fall'] for c,r in rows if c[-1]==j) for j in [0.]+LEVELS]+[sum(r['full_'+key]['success'] for c,r in rows if c[-1])]
def initial():
    qualify([('control',None)]+[(tag,read_cfg(tag)) for tag in ['mt40','ms40']],4)
if __name__=='__main__':initial()
