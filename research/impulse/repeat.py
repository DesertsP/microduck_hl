"""Verify full rerun equality via uncompressed records and parsed JSON."""
from .audit import load,folder,digest,root
import hashlib,json,gzip,sys
def compare(a,b):
    if not __debug__:raise RuntimeError('Do not disable assertions')
    out={}
    for suffix in ('','_rl','_q09','_reg','_task','_fault'):
        x,y=[folder/(n+suffix) for n in [a,b]]
        assert load(x/'design.json')==load(y/'design.json'),suffix
        if suffix=='_fault':
            assert load(x/'result.json')==load(y/'result.json')
            out[suffix]=dict(rows=len(load(x/'result.json')),data=digest(x/'result.json'))
            continue
        h=hashlib.sha256()
        with gzip.open(x/'pairs.jsonl.gz') as f,gzip.open(y/'pairs.jsonl.gz') as g:
            for n,(r,s) in enumerate(zip(f,g,strict=True),1):
                if r!=s:
                    assert json.loads(r)==json.loads(s),(suffix,n)
                h.update(r)
        out[suffix]=dict(rows=n,original_uncompressed_sha256=h.hexdigest(),
            rerun_gzip_sha256=digest(y/'pairs.jsonl.gz'))
    for file in ['summary.json','exceptions.json','tails.json','traces/series.json']:
        assert load(folder/a/file)==load(folder/b/file),file
    for file in ['traces/index.json']:
        assert load(folder/a/file)==load(folder/b/file),file
    assert load(folder/(a+'_task')/'summary.json')==load(folder/(b+'_task')/'summary.json')
    print(out)
    dest=folder/a/'replication.json'
    with dest.open('x',encoding='utf-8') as f:
        json.dump(dict(controller=load(root/'frozen/lock.json')['controller'],original=a,replay=b,verified=out),f,indent=2)
if __name__=='__main__':compare(*sys.argv[1:])
