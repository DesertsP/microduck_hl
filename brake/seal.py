"""Append-only Git artifacts. Never publish telemetry or raw device records."""
import json,hashlib,sys,shutil,gzip,subprocess
from pathlib import Path
DIR=Path(__file__).resolve().parent
OUT=DIR.parent/'local/brake'
PUB=DIR/'evidence'
def dig(p):
    h=hashlib.sha256()
    with p.open('rb') as f:
        for b in iter(lambda:f.read(1<<20),b''):h.update(b)
    return h.hexdigest()
def seal(tag):
    src=OUT/tag;dst=PUB/tag
    if (src/'stats.gz').exists():
        end=json.loads((src/'end.json').read_bytes())
        assert end['sha']==dig(src/'stats.gz')
        assert end['n']==sum(1 for _ in gzip.open(src/'stats.gz'))
    dst.mkdir(exist_ok=False,parents=True)
    meta={}
    for p in sorted(src.iterdir()):
        if p.is_dir():continue
        keep=p.suffix in {'.json','.gz','.c','.h','.md'} and p.name not in {'examples.gz','samples.gz'}
        if keep:shutil.copyfile(p,dst/p.name)
        meta[p.name]=dict(bytes=p.stat().st_size,sha256=dig(p),included=keep)
    (dst/'manifest.json').write_bytes(json.dumps(meta,indent=1).encode())
def verify():
    count=0
    for d in sorted(PUB.iterdir()):
        if not d.is_dir():continue
        for name,v in json.loads((d/'manifest.json').read_bytes()).items():
            if v['included']:
                assert dig(d/name)==v['sha256'],(d,name)
                count+=1
    print(count,'files verified')
if __name__=='__main__':
    for tag in sys.argv[1:]:seal(tag)
    verify()
