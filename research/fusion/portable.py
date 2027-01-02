"""Independent standard-library verification and extraction for the offline package."""
from pathlib import Path
import argparse,base64,hashlib,gzip,json,sys
D=Path(__file__).resolve().parent
def sha(data):return hashlib.sha256(data).hexdigest()
def js(p):return json.loads(p.read_bytes())
def check(target=None):
    if not __debug__:raise RuntimeError('Do not disable assertions')
    f=D/'frozen';e=D/'evidence'
    lock=js(f/'lock.json')
    manifest=js(e/'manifest.json')
    assert sha((f/'lock.json').read_bytes())==manifest['lock']
    for base,files in [(D,lock['scripts']),(f,lock['resources']),(e,js(e/'hashes.json')),(e,js(e/'extra.json'))]:
        for name,digest in files.items():
            assert sha((base/name).read_bytes())==digest,name
    for name,digest in zip(['walk.c','sit.c'],lock['sources'],strict=True):
        data=gzip.decompress((f/(name+'.gz')).read_bytes())
        assert sha(data)==digest
        if target:
            target.mkdir(parents=True,exist_ok=True)
            with (target/name).open('xb')as out:out.write(data)
    for prefix,(num,digest) in manifest['cases'].items():
        keys=[]
        for p in sorted(e.glob(prefix+'*.gz')):
            with gzip.open(p,'rt')as inp:
                for line in inp:
                    case,arms=json.loads(line)
                    keys.append(case if prefix=='fork' else [case[0],case[1]])
                    if prefix=='fork' and not arms:continue
                    assert len(arms)==len(manifest.get(prefix,manifest['actors']))
                    if prefix=='fork':assert len({z['pre'] for z in arms})==1
                    if prefix=='long':assert len({z['shared']for z in arms})==1
        assert len(keys)==num and sha(json.dumps(keys).encode())==digest,prefix
    for filename,(num,digest) in js(D/'static_recheck.json').items():
        with gzip.open(e/filename,'rt')as f:
            hashes=[g[1]['hash']for job,g in map(json.loads,f)]
        assert len(hashes)==num and sha(''.join(hashes).encode())==digest,filename
    html=(D/'replay.html').read_text(encoding='utf8')
    bank=json.loads(html.split('const bank=',1)[1].split(', el=id=>',1)[0])
    for item in bank['items']:
        for blob in item['choices'].values():
            scene=json.loads(gzip.decompress(base64.b64decode(blob)))
            assert len(scene['actors'])==3
            for a in scene['actors']:
                assert len(a['curves'])==1200 and len(base64.b64decode(a['rigid']))==1200*15*7*2
    print('Verified source, locked resources, trial order, paired histories, gallery and supplementary archives.')
if __name__=='__main__':
    args=argparse.ArgumentParser()
    args.add_argument('--extract',type=Path)
    check(args.parse_args().extract)
