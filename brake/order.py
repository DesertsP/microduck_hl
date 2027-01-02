"""Post-merge audit. Reverse row and actor order on paired disagreements and
systematic controls. Only verification, no tuning or additional outcomes."""
from .holdout import *
def job(k):
    return action((k,list(reversed(NAMES+['locked']))))
def setup(lock,profile):
    assert DIR.parent==A.ROOT==Path.cwd()
    setup_locked(lock,profile)
def launch(n):
    sys.path.insert(0,str(DIR.parent))
    folder=DIR/'evidence'
    audit=dict(git=subprocess.check_output(['git','rev-parse','HEAD'],text=True).strip(),
        lock=fingerprint(DIR/'freeze/lock.json'),driver=fingerprint(__file__),panels={})
    for tag in ('final_push','final_original','final_fir'):
        rows=read(tag,folder)
        keep=[(k,g)for i,(k,g)in enumerate(rows)if i%5==0 or any(g['student'][f]!=g['locked'][f]for f in ('fall','done','hard'))][::-1]
        profile='fir' if tag=='final_fir'else 'original'
        digest=hashlib.sha256()
        with ProcessPoolExecutor(n,initializer=setup,initargs=(DIR/'freeze',profile))as pool:
            for i,((k,g),(h,v))in enumerate(zip(keep,pool.map(job,[x for x,y in keep],chunksize=3)),1):
                v=json.loads(json.dumps(v,allow_nan=False))
                assert k==h and g==v,(k,[(a,b)for a in g for b in g[a]if g[a][b]!=v[a][b]])
                digest.update(json.dumps([k,v],sort_keys=True).encode())
                if not i%300:print(tag,i,len(keep),flush=True)
        assert i==len(keep)
        audit['panels'][tag]=dict(count=i,actors=6,sha=digest.hexdigest(),archive=fingerprint(folder/tag/'stats.gz'))
    with (DIR/'ORDER.json').open('x')as f:json.dump(audit,f,indent=1)
if __name__=='__main__':launch(int(sys.argv[1]))
