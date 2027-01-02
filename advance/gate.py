"""Lock once, execute holdout, then report without modifying a coefficient."""
from .campaign import *
from .mission import workflow,stream_base
from . import evaluate as measurement
from impulse import regress
from impulse.finalsuite import now
from importlib.metadata import distribution
FROZEN=DIR/'frozen'
RESULT=DIR/'evidence'
EXPECT='e23c16488c7e8bf7abdcf885962c689b1de6b8322741f95c8d587a1b2929f5d0'
FILES=['study.py','evaluate.py','mission.py','delivery.py','reward.py','motion.py','gate.py']
DEPENDENCIES=['experiment01/score.py','experiment01/omni.py','sim/frozen_env.py',
              'sim/native.py','terrain/reference.py','terrain/contact.py','terrain/bench.py',
              'rise/lab.py','v2/regress/harness.py']
def fingerprint(src):
    meta=metadata(src)
    cases=plan()
    assert sha(dump(cases).encode())==EXPECT
    assert len(cases)==38880 and meta['execution']==HASH
    tool=Path(distribution('triton-windows').locate_file('triton/runtime/tcc/tcc.exe'))
    meta.update(design=EXPECT,workflow=[92100000,1296],legacy=[92200000,32],
        service_driver=sha(arena_mock(src).encode()),mission_engine=sha(stream_base().encode()),
        cc=sha(tool.read_bytes()),library=sha((tool.parent/'libtcc.dll').read_bytes()),
        scoring={f:sha((DIR/f).read_bytes().replace(b'\r\n',b'\n')) for f in FILES},
        dependencies={f:sha((ROOT/f).read_bytes().replace(b'\r\n',b'\n')) for f in DEPENDENCIES})
    return meta
def freeze(name):
    stage=STORE/'stage'/name
    src=(stage/'source.c').read_bytes().decode()
    manifest=json.loads((stage/'design.json').read_text())
    assert manifest['source']==sha(src.encode())
    assert manifest['cases'][0][0]==91300000 and (stage/'end.json').is_file()
    assert 'API void set_b(' not in src and 'load_cradle(' not in src and 'set_launch(' not in src
    assert 'API int task_r(' in src and 'API int candidate(' in src
    if FROZEN.exists() or RESULT.exists():raise FileExistsError('Existing seal or results')
    meta=fingerprint(src)
    system_checks=checks(src)
    Lab(True,source=src)
    FROZEN.mkdir()
    (FROZEN/'controller.c').write_bytes(src.encode())
    (FROZEN/'settings.json').write_bytes((stage/'config.json').read_bytes())
    stamp=dict(at=now(),name=name,checks=system_checks,metadata=meta,settings=sha((stage/'config.json').read_bytes()))
    (FROZEN/'lock.json').write_bytes(json.dumps(stamp,indent=2).encode())
    print(now(),name,meta['controller'],flush=True)
def locked():
    src=(FROZEN/'controller.c').read_bytes().decode()
    meta=json.loads((FROZEN/'lock.json').read_text())
    if meta['metadata']!=fingerprint(src) or meta['settings']!=sha((FROZEN/'settings.json').read_bytes()):
        raise RuntimeError('Frozen evaluation identity mismatch')
    return src
def bench_suite(out,src,cases,workers,shards,tracks=('full','walk')):
    actors=['base','test','execution']
    for mode in tracks:
        for i in range(shards):
            segment=cases[len(cases)*i//shards:len(cases)*(i+1)//shards]
            folder=out/(mode+str(i))
            if (folder/'end.json').is_file():
                meta=json.loads((folder/'design.json').read_text())
                if meta['controller']!=sha(src.encode()) or meta['cases']!=[list(c) for c in segment]:raise RuntimeError('different run')
                load(folder)
                continue
            detail(folder,segment,actors,src,[mode],workers)
def side(out,src,workers,n,seed):
    workflow(out/'service',src,seed,n,workers)
    regress.OUT=out
    regress.regression('legacy',src,seed+100000,32 if n==1296 else 4,workers)
def run(job,workers=8):
    if not __debug__:raise RuntimeError('keep assertions enabled')
    src=locked()
    print('begin',job,now(),flush=True)
    RESULT.mkdir(exist_ok=True)
    if job in ['all','common','full','walk']:
        bench_suite(RESULT,src,plan(),workers,6,[job] if job in ['full','walk'] else ['full','walk'])
    if job in ['all','service']:side(RESULT,src,workers,1296,92100000)
    print('end',job,now(),flush=True)
if __name__=='__main__':run(sys.argv[1],int(sys.argv[2]))
