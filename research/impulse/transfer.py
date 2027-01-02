"""Audit side-thread evidence and isolate the first five frames on G37.
The injected onset is an offline causal experiment only, not a controller feature.
"""
from .demonstrate import *
from .queries import init_net,ask
from .kinematics import describe
from collections import Counter
REVIEW=ROOT.parent/'microduck_rl_review_0101'
def review():
    d=np.load(REVIEW/'rescue.npz',allow_pickle=False)
    metrics=json.loads((REVIEW/'metrics.json').read_bytes())
    idx=json.loads((REVIEW/'index.json').read_bytes())
    parent_data=read('teacher')
    for r in idx:
        c,z=parent_data[r['id']]
        assert c==r['case'] and c[-1]>0 and c[1] not in ('stand','stop')
        a,b=z['full_base'],z['full_execution']
        if r['tag']=='negative':assert b['fall'] and not a['fall']
        elif r['tag']=='strict':assert a['fall'] and b['success']
        elif r['tag']=='balance':assert a['fall'] and not b['fall'] and not b['hard'] and not b['success']
        else:assert b['hard']
    m=np.load(CACHE/'matched.npz')
    tab=dict(zip(m['ids'],m['frames']))
    assert np.array_equal(np.stack([tab[j][[0,2]] for j in d['teacher_id']]),d['pair'])
    assert metrics['policy.onnx']['sha']==sha(MODEL.read_bytes())
    init_net()
    pred=ask(d['obs'].reshape(-1,61))
    actual=d['action'].reshape(-1,14)
    err=float(abs(pred-actual).max())
    assert err==0.
    summary=dict(hashes={f:sha((REVIEW/f).read_bytes()) for f in ('rescue.npz','extract.py','index.json','metrics.json')},
          model=metrics['policy.onnx']['sha'],counts=Counter(r['tag'] for r in idx),max_error=err,frames=len(pred))
    print(summary,flush=True)
    summary['kinematics']={}
    for tag in ['strict','balance','negative']:
        cases=[r['case'] for r in idx if r['tag']==tag]
        pair=[tab[r['id']] for r in idx if r['tag']==tag]
        summary['kinematics'][tag]=[describe(cases,np.stack([a[i] for a in pair]),5,(69,71,34,62)) for i in [0,2]]
        summary['kinematics'][tag].append(metrics[tag]['100ms'])
    return summary,[r for r in idx if r['tag']!='excluded']
def src():
    return fused()+TEACH+"""
static int first_r,bits_r,base_r;
API void at_r(int start,int mask,int base){first_r=start;bits_r=mask;base_r=base;}
API int inject_r(const double*p,double*s,const double*o,double*u){
    int t=(int)s[3522]++;
    int rc=base_r?adaptive(p,s,o,u):candidate(p,s,o,u);
    if(rc||s[0]!=NORMAL||t<first_r||t>=first_r+duration)return rc;
    double v[14];
    if(advisor(p,s,o,v))return lockout(s,38);
    for(int j=0;j<14;j++)if(bits_r&(1<<j))u[j]=o[34+j]+clip1(v[j]-o[34+j],.39);
    if(allocate(u))return lockout(s,10);
    inside(s,u,1.);
    return rc;
}
"""
def setup(code):
    global lab
    lab=Lab(True,walk=False,source=code)
    lab.dll.mentor_r.argtypes=[ct.c_void_p,ct.c_int];lab.dll.mentor_r.restype=None
    lab.dll.at_r.argtypes=[ct.c_int]*3;lab.dll.at_r.restype=None
    lab.policies['inject']=lab.dll.inject_r
def branch(job):
    item,d,bits,base=job
    c=item['case'];t=c[3]
    lab.dll.mentor_r(lab.policies['export'],d)
    lab.dll.at_r(t,bits,base)
    data=lab.simulate(c,'inject')
    y,z,aux,s,x,seg,off=data
    assert s[9]!=38
    a=score(c,data)
    a['gyro100']=float(np.linalg.norm(y[t:t+5,16:18],axis=1).max())
    a['stride300']=float(np.linalg.norm((z[t:t+15,-1,12:16]-z[t-1,-1,12:16]).reshape(-1,2),axis=1).max()*1000)
    return item,a
def experiment():
    summary,rows=review()
    src0=src();folder=OUT/'transfer2';folder.mkdir(exist_ok=False)
    full=16383;pitch=(1<<2)+(1<<3)+(1<<11)+(1<<12);sag=pitch+(1<<4)+(1<<13)
    head=480
    settings=[(0,0),(5,pitch),(5,sag),(5,full-head),(5,head),(5,full),(12,full),(28,full)]
    (folder/'design.json').write_text(dump(dict(summary=summary,rows=rows,settings=settings,source=sha(src0.encode()))))
    original=read('teacher')
    seen={}
    with ProcessPoolExecutor(8,initializer=setup,initargs=(src0,)) as p,gzip.open(folder/'pairs.jsonl.gz','xb') as f:
        for base in [1,0]:
            for d,bits in settings:
                result=[]
                for r,a in p.map(branch,[(i,d,bits,base) for i in rows],chunksize=3):
                    z=original[r['id']][1]['full_base']
                    uid=(base,r['id'])
                    if not d:seen[uid]=a['prefix']
                    assert a['prefix']==seen[uid]
                    a['same_parent_prefix']=a['prefix']==z['prefix']
                    if base:assert a['same_parent_prefix']
                    if base and not d:assert a['hash']==z['hash']
                    f.write((dump([r['id'],base,d,bits,a])+'\n').encode())
                    result.append((r['tag'],a))
                print(base,d,bits,[(tag,sum(not a['fall'] for k,a in result if k==tag),sum(a['success'] for k,a in result if k==tag)) for tag in ('strict','balance','negative')],flush=True)
    (folder/'end.json').write_text(dump(dict(episodes=2*len(rows)*len(settings),sha256=sha((folder/'pairs.jsonl.gz').read_bytes()))))
if __name__=='__main__':experiment()


