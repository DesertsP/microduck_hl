"""Development-only comparisons of entry cues, outcomes and counterexamples."""
from .risk import *
def extract(tag):
    rows=read(tag)
    bank,act=load('bank')
    idx={tuple(c):i for i,(c,r) in enumerate(bank)}
    ix,x,fall,eta=signals('bank')
    margin=estimate(x,'risk1')
    marks=np.zeros((len(bank),101))-100.
    marks[tuple(ix.T)]=margin
    out=[]
    for c,r in rows:
        i=idx[tuple(c)]
        b,z,k=r['base'],r['test'],r['cfg']
        if not z['trigger']:continue
        t=first((marks[i]>k[0])&(np.linalg.norm(act[i,:,3:5],axis=1)>k[2]))
        if t<0:continue
        v=act[i,t]
        dx,dy=v[3]+.055*v[1],v[4]-.055*v[0]
        heading=int(np.round(np.arctan2(dy,dx)*4/np.pi))%8
        out.append(dict(seed=c[0],task=c[1],ground=c[2],direction=heading,pre=b['phase'],
          tilt=round(float(np.linalg.norm(v[3:5])),3),risk=round(float(np.hypot(dx,dy)),3),
          margin=round(float(marks[i,t]),2),when=int(t)-12,age=b['at']-c[3]-int(t)+12,
          threshold=k[0],saved=b['fall'] and not z['fall'],lost=not b['fall'] and z['fall'],
          passed=b['fall'] and z['success'],failed=not b['fall'] and b['success'] and not z['success'],
          fall=b['fall'],cfg=k,head=b['peaks'][0],trunk=b['peaks'][2]))
    (OUT/tag/'audit.json').write_text(dump(out))
    return out
def describe(tag):
    out=extract(tag)
    for field in ['direction','task','pre']:
        for v in sorted(set(z[field] for z in out)):
            a=[z for z in out if z[field]==v and z['threshold']<=2.]
            print(v,len(a),[sum(z[k] for z in a) for k in ['fall','saved','lost','passed','failed']])
    for z in [q for q in out if q['lost']][:5]:print(z)
if __name__=='__main__':describe(sys.argv[1])

