"""Export only the accepted reverse callback. The default q09 skill stays intact."""
import json
import hashlib
from rr.controller import HERE, walk, native

def export(folder):
    native.verify()
    config=json.loads((HERE/'config.json').read_bytes())
    source=walk(*config['walk']).encode()
    design=json.loads((HERE/'evidence/holdout/design.json').read_bytes())
    if hashlib.sha256(source).hexdigest()!=design['sha256']['walk']:
        raise ValueError('controller differs from tested source')
    folder.mkdir(parents=True,exist_ok=False)
    (folder/'source.c').write_bytes(source)
    (folder/'knobs.json').write_text(json.dumps({'RR01':[0]*12}))

if __name__=='__main__':
    export(HERE.parent/'runs'/'rr_reverse')
