"""Cross-event analysis only. Do not optimize plants on outcome or actual late state."""
from . import natural as N
from .arena import *
def data(folder,name):
    return {tuple(k):g for k,g in map(json.loads,gzip.open(folder/name))}
def describe(raw,keys):
    out={}
    for actor in ['q12','joint','onnx']:
        m=[]
        for i in [0,1]:
            a=[raw[i,j][actor] for j in keys]
            m.append(dict(n=len(a),fall=sum(v['fall'] is not None for v in a),
                back=sum(v['back'] is not None for v in a),fault=sum(v['fault'] is not None for v in a),
                stable=sum(v['stable'] for v in a),
                errors=[round(float(np.median([r[k] for r in a])),3) for k in ('angle','gyro','q')]))
        out[actor]=m
    out['both']=sum(all(raw[i,j]['q12']['back'] is not None for i in [0,1]) for j in keys)
    out['timing']=sum(all(raw[i,j]['q12']['back'] is not None for i in [0,1]) and
        abs(raw[0,j]['q12']['back']-90)<=5 and raw[1,j]['q12']['back']>=59 for j in keys)
    return out
def report():
    d=TMP/'transfer01';d.mkdir(exist_ok=False)
    root=HERE/'balance/distribution01'
    raw=data(root,'pre.gz')
    keys=json.loads((root/'lock.json').read_bytes())
    N.initialize()
    groups={}
    # 0 to 400 ms on the OTHER event only. All predictions remain closed
    # loop from the sit request. This retrospective test is not a blind test.
    for i in [0,1]:
        N.use(i);r=N.r
        ref=r.real[r.T:r.T+21:5]
        pitch=np.degrees(np.arctan2(ref[:,14],-ref[:,16]))
        def loss(j):
            return float(np.mean(np.square(np.array(raw[i,j]['q12']['pitch'][:5])-pitch)))
        for subset,start in [('raw',0),('filtered',256)]:
            ordered=sorted(keys[start:start+256],key=loss)
            groups[str(i)+subset]=ordered[:32]
    (d/'keys.json').write_text(json.dumps(dict(pre=fingerprint(root/'pre.gz'),keys=groups)))
    groups.update(raw=keys[:256],filtered=keys[256:])
    results={key:describe(raw,ids) for key,ids in groups.items()}
    local=data(TMP/'local02','rows.gz')
    ids=[k[1] for k in local if k[0]==0]
    results['center']=describe(local,['center'])
    results['local']=describe(local,[v for v in ids if v.startswith('local')])
    results['single']=describe(local,[v for v in ids if not v.startswith('local') and v!='center'])
    for key,group in results.items():
        print(key,group['both'],group['timing'],[(a['back'],a['errors']) for a in group['q12']])
    (d/'summary.json').write_text(json.dumps(results,indent=1))
if __name__=='__main__':report()
