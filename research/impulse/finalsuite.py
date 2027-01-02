"""One immutable controller and one lock. Use a different run prefix to reproduce."""
from .delivery import compose,contracts
from .verify import *
from .censor import review
from .recovery import engine_r,mock
import datetime as dt,platform,mujoco as mj,onnxruntime as ort
FROZEN=HERE/'frozen'
HASH='1cbf8730eadd75a5704332c9f3c10f60bfa9412135b907831c9dbd731ce1795f'
def now():
    return dt.datetime.now(dt.timezone(dt.timedelta(hours=8))).isoformat(timespec='seconds')
def stages():
    return grid(8310000,1296,[.14,.24,.34,.44,.54,.68])
def metadata(src):
    import sim.frozen_env as env
    return dict(controller=sha(src.encode()),parent=sha(parent().encode()),gains=LOCK['sources']['merged'][1],
        constants=sha((native.PKG/'constants.bin').read_bytes()),execution=sha(MODEL.read_bytes()),
        engine=sha(engine().encode()),walk=sha(bench.source().encode()),recovery=sha(engine_r().encode()),
        mock=sha(mock(src).encode()),profiles={n:list(env.PROFILES[n]) for n in ['execution','export']},
        python=platform.python_version(),mujoco=mj.__version__,numpy=np.__version__,ort=ort.__version__,
        main=sha(dump(stages()).encode()),continuation=sha(dump(tasks(8330000,432)).encode()),
        scripts={f.name:sha(f.read_bytes().replace(b'\r\n',b'\n')) for f in
          [HERE/n for n in ('suite.py','world.py','instrument.c','recovery.py','mock.c','faults.py','regress.py','censor.py','finalsuite.py')]})
def freeze():
    from .seal import selected
    src=selected()
    assert src.startswith(parent()) and 'advisor' not in src and 'mentor_r' not in src
    assert 'API int task_r(' in src and 'API int candidate(' in src
    meta=metadata(src)
    assert meta['execution']==HASH
    Lab(network=True,source=src)
    print(contracts(src))
    FROZEN.mkdir(exist_ok=False)
    (FROZEN/'impulse.c').write_bytes(src.encode())
    meta['frozen']=now()
    (FROZEN/'lock.json').write_bytes(json.dumps(meta,indent=2).encode())
    print(meta['frozen'],meta['controller'],flush=True)
def restore():
    src=(FROZEN/'impulse.c').read_bytes().decode()
    meta=json.loads((FROZEN/'lock.json').read_bytes())
    meta.pop('frozen')
    new=metadata(src)
    if new!=meta:raise ValueError([k for k in meta if meta[k]!=new[k]])
    return src
def evaluate(stage,prefix='blind',workers=9):
    src=restore()
    cases=stages()
    print('begin',stage,now(),flush=True)
    if stage=='core':execute(prefix,cases,['base','test'],['full','walk'],workers,src)
    elif stage=='teacher':execute(prefix+'_rl',cases,['execution'],['full'],workers)
    elif stage=='q09':execute(prefix+'_q09',cases[:432*7],['code'],['full'],workers)
    elif stage=='task':batch(prefix+'_task',src,tasks(8330000,432),workers)
    elif stage=='fault':verify(prefix+'_fault',prefix+'_task',src,workers)
    elif stage=='regression':regression(prefix+'_reg',src,8340000,24,workers)
    elif stage=='tails':review(prefix)
    else:raise ValueError(stage)
    print('end',stage,now(),flush=True)
if __name__=='__main__':
    if sys.argv[1]=='freeze':freeze()
    else:
        for stage in ('core','task','teacher','q09','regression','fault','tails') if sys.argv[1]=='all' else sys.argv[1].split(','):
            evaluate(stage,*sys.argv[2:3])



