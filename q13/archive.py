"""Append-only public archive of simulation outcomes and derived diagnostics."""
from .arena import *
from shutil import copyfile
OUT=HERE/'balance'
def keep(tag):
    src=TMP/tag;dst=OUT/tag
    dst.mkdir(parents=True,exist_ok=False)
    index={}
    for f in sorted(src.iterdir()):
        if f.is_dir():continue
        # The only NPZs here are simulation trajectories. Never copy private logs.
        include=f.suffix in ('.json','.c','.gz') or (f.suffix=='.npz' and tag=='support01')
        if f.suffix=='.npz' and tag=='fork01':
            z=np.load(f)
            path=dst/(f.stem+'-window.npz')
            np.savez_compressed(path,**{n:a[221:312] for n,a in z.items()})
            index[path.name]=[fingerprint(path),path.stat().st_size,True]
        index[f.name]=[fingerprint(f),f.stat().st_size,include]
        if include:copyfile(f,dst/f.name)
    (dst/'manifest.json').write_bytes(json.dumps(index,indent=1).encode())
def verify():
    for d in sorted(OUT.iterdir()):
        if not d.is_dir():continue
        for name,(h,n,include) in json.loads((d/'manifest.json').read_bytes()).items():
            if include:assert (d/name).stat().st_size==n and fingerprint(d/name)==h
        if (d/'stats.gz').exists() and (d/'end.json').exists():
            rows=read(d.name,OUT)
            assert len(rows)==json.load(open(d/'end.json'))['n']
        print(d.name,'checked')
if __name__=='__main__':
    for tag in sys.argv[1:]:keep(tag)
    verify()
