"""Replay locked sources as two immutable C units, including the exact blind input streams."""
from .blind import *
from . import audit
def boot():
    meta=json.loads((locked/'lock.json').read_bytes())
    a,c=[gzip.decompress((locked/name).read_bytes()).decode() for name in ('walk.c.gz','sit.c.gz')]
    assert [j.sha(x.encode())for x in (a,c)]==meta['sources']
    j.setup_world(a)
    b.H.setup(frozen=params,body=(seat/'extension.c').read_text())
    b.H.lib=ct.CDLL(str(native.compile_text('fusion_seat',c)))
    j.lab.dll.candidate.argtypes=[ct.c_void_p]*4
    b.H.lib.candidate=j.lab.dll.candidate
    j.inputs_for=command
def check(v):
    (mode,case),target=v
    if mode=='long':
        r=j.trial(case,'test')
        assert r['controls']==target['controls'],case
        value=r['hash']
    elif mode=='seat':value=chair(case,initial,'locked')['hash']
    else:
        sim=j.lab.sims['full']
        req=np.empty((350,3))
        sim.lib.navigator(req.ctypes.data,1,1,case[3]);sim.lib.set_capture(None)
        callback=j.lab.policies['test']
        try:
            j.lab.policies['test']=j.lab.dll.candidate
            y=j.lab.simulate(case,'test')[0]
        finally:j.lab.policies['test']=callback
        value=j.sha(y.tobytes())
    assert value==target['hash'],(mode,case)
    return value
def main():
    sys.path.insert(0,str(root.parent))
    verification={}
    with ProcessPoolExecutor(12,initializer=boot) as pool:
        for name in ('long','seat','short'):
            for p in sorted(archive.glob(name+'*.gz')):
                t=time.time()
                with gzip.open(p,'rt')as inp:
                    jobs=[(job,g[1]) for job,g in map(json.loads,inp)]
                vals=list(pool.map(check,jobs,chunksize=8))
                verification[p.name]=[len(vals),j.sha(''.join(vals).encode())]
                print(p.name,len(vals),round(time.time()-t,2),flush=True)
                (out/'recheck.json').write_text(json.dumps(verification,indent=1))
if __name__=='__main__':main()
