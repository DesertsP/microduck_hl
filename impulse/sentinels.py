"""Save and verify the post-freeze service failures, including a missed attempt."""
from .finalsuite import restore
from .recovery import Sequence,entry
from .statistics import *
def main(name):
    dst=OUT/(name+'_task')/'sentinels'
    dst.mkdir(exist_ok=False)
    lab=Sequence(restore())
    records=[]
    for c,k,f,r in read(name+'_task'):
        t=r['test']
        if t['relapse']<0 and t['jump']<=.3901 and not (t['fall'] and t['begin']<0):continue
        q,(y,z,log,x)=entry(c,k,f,'test',lab)
        assert q==t
        i=int(np.abs(np.diff(y[:,78:92],axis=0)).max(axis=1).argmax())+1
        path=dst/(str(c[0])+'.npz')
        np.savez_compressed(path,y=y,z=z,log=log,x=x)
        fault=q['failure']
        if fault>=0:assert ((y[fault:,15].astype(int)&16)>0).all()
        data=dict(case=c,kind=k,sha256=sha(path.read_bytes()),result=q,frame=i,
            phase=log[i-1:i+1,:2].astype(int).tolist(),after_stop=0<=q['halt']<q['relapse'])
        records.append(data)
        print(c[0],q['relapse'],q['jump'],i,data['phase'])
    (dst/'index.json').write_text(dump(records))
if __name__=='__main__':main(sys.argv[1])
