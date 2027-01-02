"""Supplement only: perturb the robot after it has resumed a task.
Starts on prior development cases, and never supplies an event flag to the policy.
"""
from .finalsuite import *
from .recovery import Sequence,packet
from collections import Counter
def boot(src):
    global lab
    lab=Sequence(src)
def trial(job):
    c,k,r,q=job
    t=r['walk']+40
    alpha=(c[0]%8)*np.pi/4
    def extra(x,b,d,z):
        packet(c,k,'ok')(x,b,d,z)
        x[t:t+5,7:10]=[np.cos(alpha)*10*q,np.sin(alpha)*10*q,0.]
    y,z,aux,s,x,seg,off=lab.simulate(c,'test',length=1075,extra=extra)
    if q==0:assert sha(y.tobytes())==r['hash']
    assert first(aux[:,1]==3)==r['walk']
    f=(z[:,:,9]<.07)|(z[:,:,10]<2**-.5)
    fault=first(aux[:,1]==5)
    repeat=bool(np.any((aux[r['walk']:,0]>=2)&(aux[r['walk']:,0]<=5)))
    assert not repeat
    if fault>=0:assert np.all((y[fault:,15].astype(int)&16)>0)
    return c,k,q,dict(onset=t,heading=c[0]%8,fall=bool(f[t:].any()),locked=fault>=0,reason=int(s[9]),
        upright=bool(max(angles(y)[0][-25:])<8),repeat=repeat,pre=sha(y[:t].tobytes()),hash=sha(y.tobytes()))
if __name__=='__main__':
    src=restore();folder=OUT/'aftercare';folder.mkdir(exist_ok=False)
    cases=[(c,k,a['test']) for c,k,f,a in read('final_dev') if a['test']['walk']>=0]
    levels=[0.,.1,.24,.4]
    (folder/'design.json').write_text(dump(dict(levels=levels,source=sha(src.encode()),cases=len(cases))))
    prefixes={};summary={}
    with ProcessPoolExecutor(8,initializer=boot,initargs=(src,)) as p,gzip.open(folder/'pairs.jsonl.gz','xb') as f:
        for q in levels:
            rows=list(p.map(trial,[(c,k,a,q) for c,k,a in cases],chunksize=3))
            for c,k,j,r in rows:
                if q==0:prefixes[c[0]]=r['pre']
                assert prefixes[c[0]]==r['pre']
                f.write((dump([c,k,j,r])+'\n').encode())
            summary[q]=dict(n=len(rows),falls=sum(r['fall'] for c,k,j,r in rows),
                locked=sum(r['locked'] for c,k,j,r in rows),upright=sum(r['upright'] for c,k,j,r in rows),
                repeat=sum(r['repeat'] for c,k,j,r in rows))
            print(q,summary[q],flush=True)
    (folder/'end.json').write_text(dump(dict(episodes=len(cases)*len(levels),summary=summary,sha256=sha((folder/'pairs.jsonl.gz').read_bytes()))))

