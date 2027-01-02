"""Aggregate only. Keep all source telemetry outside the repository."""
from .world import *
import gzip,collections
def telemetry():
    out=[]
    for p in sorted((ROOT.parent/'microduck_deploy/out/sysid').glob('*/samples.jsonl.gz')):
        digest=sha(p.read_bytes())
        if digest!=(p.parent/'SHA256SUMS').read_text().split()[0]:raise ValueError('capture checksum')
        raw=[r['data'] for r in map(json.loads,gzip.open(p)) if r['kind']=='frame']
        seen={};conflicts=set()
        for r in raw:
            k=r['t_ns']
            if k in seen and seen[k]!=r:conflicts.add(k)
            seen[k]=r
        unique=[seen[k] for k in sorted(seen) if k not in conflicts]
        r=[z for z in unique if z['policy']=='walk' and not z['safety']['fallen'] and not z['safety']['limp'] and not z['safety']['picked_up']]
        def q(v):
            return np.round(np.percentile(v,[50,95,99]),4).tolist() if len(v) else []
        out.append(dict(label=p.parent.name.split('-')[1],digest=digest,count=len(raw),unique=len(unique),ambiguous=len(conflicts),walking=len(r),
            dt_ms=q(np.diff([z['t_ns'] for z in unique])/1e6),hz=q([z['loop']['hz'] for z in r]),
            gyro=q([np.linalg.norm(z['imu']['gyro']) for z in r]),tilt=q([np.degrees(np.arctan2(np.linalg.norm(z['safety']['gravity'][:2]),-z['safety']['gravity'][2])) for z in r])))
    return out
def rl():
    root=ROOT.parent/'microduck_heuristic/runs'
    out={}
    for f in sorted((root/'dev-002').glob('*onnx.npz')):
        a=np.load(f);obs=a['obs'];raw=a['raw']
        out[f.stem]=dict(n=len(obs),gyro95=round(float(np.percentile(np.linalg.norm(obs[:,:3],axis=1),95)),3),
                          travel=round(float(np.linalg.norm(a['qpos'][-1,:2]-a['qpos'][0,:2])),4),peak_jump=round(float(abs(np.diff(raw,axis=0)).max()),4))
    d=np.load(root/'rescue01/queries.npy',mmap_mode='r')
    assert d.shape[1:]==(112,84)
    agg={}
    for start in range(0,len(d),512):
        z=d[start:start+512].reshape(-1,84)
        z=z[z[:,83]==1].astype(float)
        rate=np.linalg.norm(z[:,:2],axis=1)
        for key,m in [('low',rate<1),('turn', (rate>=1)&(rate<3)),('rapid',rate>=3)]:
            a=z[m];delta=a[:,65:79]-a[:,51:65]
            v=agg.setdefault(key,np.zeros((5,14)))
            v[0]+=len(a);v[1]+=abs(delta).sum(0);v[2]+=(a[:,:1]*delta).sum(0);v[3]+=(a[:,1:2]*delta).sum(0)
            v[4]+=(a[:,3:4]*delta).sum(0)
    return dict(trajectories=out,teacher={k:dict(n=int(v[0,0]),mae=np.round(v[1]/v[0],5).tolist(),cross=np.round(v[2:]/v[0],6).tolist()) for k,v in agg.items()})
if __name__=='__main__':
    results=dict(real=telemetry(),old=rl())
    (OUT/'reference.json').write_text(json.dumps(results,indent=2))
    for r in results['real']:print(r['label'],r['walking'],r['hz'],r['gyro'],r['tilt'])
    print(len(results['old']['trajectories']),[(k,v['n'],v['mae']) for k,v in results['old']['teacher'].items()])

