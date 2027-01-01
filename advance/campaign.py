from .rapid import *
from .cradle import cradle,table
from .micro import assisted,launch,small,update
def assemble(cfg,guard_table=None,precise=True):
    """Generate one immutable implementation with no experiment selector."""
    enable_rapid()
    m,k=cfg[0],cfg[1].copy()
    if guard_table is not None:k[61]=7.
    src=build((m,k))
    if guard_table is not None:src=cradle(src,guard_table)
    src=assisted(update(src,launch()),50)
    if precise:src=small(src,.063,.071,.15,.21)
    assert 'load_cradle(' not in src and 'set_launch(' not in src
    assert src.count('API int candidate(')==1 and 'set_b(' not in src
    return src
def stage_cases():
    return plan(91300000,1296)
def stage(tag,cfg=None,tbl=None,workers=4):
    folder=STORE/'stage'
    folder.mkdir(exist_ok=True)
    src=restore() if cfg is None else assemble(cfg,tbl)
    if cfg:print(tag,checks(src),flush=True)
    cases=stage_cases()
    actors=['base','execution'] if cfg is None else ['test']
    suite.execute('stage/'+tag,cases,actors,['full'],workers,src)
    (folder/tag/'config.json').write_text(dump([cfg,tbl]))
def trial_cfg(name):
    if name.startswith('rapid'):return get('rapid1',int(name[5:]))
    if name.startswith('perf'):return get('perform',int(name[4:]))
    if name.startswith('blend'):return options()[int(name[5:])]
    if name.startswith('i'):return get('integrate',int(name[1:]))
    return read_cfg(name)
def entry(name,tbl=None,workers=4):
    stage(name,trial_cfg(name),tbl,workers)
if __name__=='__main__':
    stage('control')
    entry('i61',table('cradle1'))
