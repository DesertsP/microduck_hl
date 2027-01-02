"""Selected full 96-column development windows. Playback, never deployment.
Keep exact dtype, no downsampling and no interpolation. The complete traces
are stored locally. Endpoints below use a half-open interval.
"""
from .archive import HERE,OUT,sha,create
import json,io,numpy as np,gzip
def pack(label,actor,first,tail,whole=False):
    root=HERE/'evidence'/label
    source=OUT/label
    buf=io.BytesIO();data={};parts={}
    rows=[json.loads(x) for x in gzip.decompress((root/'matched.jsonl.gz').read_bytes()).splitlines()]
    for row in rows:
        tag=row['actor']
        if tag not in ('code',actor):continue
        y=np.load(source/(tag+'.npz'))['y']
        assert y.ndim==2 and y.shape[1]==96 and sha(y)==row['trajectory']
        bound=[[0,len(y)]] if whole else [[first-40,first+61],[len(y)-tail,len(y)]]
        for j,(lo,hi) in enumerate(bound):
            key=tag+'_'+str(j)
            data[key]=y[lo:hi].copy()
            parts[key]=dict(case=[row[k] for k in ('seed','task','kind','stress')],
                actor=tag,start=lo,end_exclusive=hi,n_total=len(y),full_sha256=row['trajectory'],
                sha256=sha(data[key]),dtype=y.dtype.str)
    assert len(parts)==(2 if whole else 4)
    np.savez_compressed(buf,**data)
    create(root/'critical.npz',buf.getvalue())
    create(root/'critical.json',(json.dumps(dict(file_sha=sha(buf.getvalue()),parts=parts),indent=1)+'\n').encode())
    print(label,len(buf.getvalue()),len(parts))
def check():
    for label in ['long1','patch2']:
        root=HERE/'evidence'/label
        d=json.loads((root/'critical.json').read_bytes())
        assert d['file_sha']==sha((root/'critical.npz').read_bytes())
        archive=np.load(root/'critical.npz',allow_pickle=False)
        for key,m in d['parts'].items():
            y=archive[key]
            assert sha(y)==m['sha256'] and y.shape==(m['end_exclusive']-m['start'],96)
            assert y.dtype.str==m['dtype']
if __name__=='__main__':
    pack('long1','B76',2629,164)
    pack('patch2','B76',173,110,True)
    check()
