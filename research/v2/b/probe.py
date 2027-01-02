"""Development-only counterfactual starts with clipped velstand under q09 limits.
Never linked from the evaluated controller. Replays and SHA verify the common prefix.
"""
import argparse, ctypes as ct, hashlib, json, os, sys, time, multiprocessing as mp
from pathlib import Path
from collections import Counter
import numpy as np
from terrain.bench import Bench
from sim.native import PKG, compile_text
from sim.frozen_env import Controller

TRAIN=Path('runs/terrain/v2train')
OUT=Path('runs/v2/b')
HOOK=r"""
typedef int (*tx)(const double*,double*,const double*,double*);
static int at, until, mode;
static tx expert;
API void play(int start,int duration,int scheme,tx fn){
    at=start;until=at+duration;mode=scheme;expert=fn;
}
API int splice(const double*p,double*s,const double*o,double*u){
    double *a=s+3800;
    int ret=control(p,s,o,u);
    int t=(int)(a[19]++);
    if(ret||s[0]!=NORMAL||t<at||t>=until)return ret;
    double b[14];
    int err=expert(p,s,o,b);
    if(err)return err;
    if(a[20]==0.)a[21]=a[19];
    a[20]+=1.;
    for(int i=0;i<14;i++){
        int j=i<9?i:i-9;
        if(mode==1 && (j<2||j>4))continue;
        if(mode==2 && (j<2||j>3))continue;
        if(mode==3 && (i>4&&i<9))continue;
        u[i]=o[34+i]+clip1(b[i]-o[34+i],.39);
    }
    if(allocate(u))return lockout(s,10);
    inside(s,u,1.);
    return APPLIED;
}"""
def key(r):
    return (r['seed'],r['task'],r['kind'],r['stress'])
def name(r):return '{seed}-{task}-{kind}-{stress}'.format(**r)
def data(train=TRAIN):return [json.loads(l) for l in (train/'stats.jsonl').read_text().splitlines()]
def trace(r,train=TRAIN):
    with np.load(train/'traces'/(name(r)+'-code.npz')) as z:y=z['y']
    assert hashlib.sha256(y).hexdigest()==r['trajectory']
    return y
def init(model,dest):
    global b,d,out
    b=Bench(model,False)
    d=ct.CDLL(str(compile_text('bswap',(PKG/'controller.c').read_text(encoding='utf8')+HOOK)))
    d.play.argtypes=[ct.c_int,ct.c_int,ct.c_int,Controller]
    d.play.restype=None
    b.policies['swap']=d.splice
    out=dest
def job(it):
    r,delay,dur,scheme,save=it
    y=trace(r)
    t=max(0,r['first10']+delay)
    d.play(t,dur,scheme,b.policies['export'])
    row,z,_=b.run(*key(r),actor='swap',trace=True)
    assert np.array_equal(y[:t],z[:t])
    row.update(delay=delay,duration=dur,mode=scheme,at=t)
    if save:
        np.savez_compressed(out/'traces'/f'{name(r)}_{delay}_{dur}_{scheme}.npz',y=z)
    return row

def main():
    p=argparse.ArgumentParser()
    p.add_argument('run')
    p.add_argument('--model',required=True)
    p.add_argument('--delays',nargs='+',type=int,default=[-12,-6,-3,0,3])
    p.add_argument('--durations',nargs='+',type=int,default=[500])
    p.add_argument('--schemes',nargs='+',type=int,default=[0])
    p.add_argument('--save',action='store_true')
    p.add_argument('--all10',action='store_true')
    p.add_argument('--workers',type=int,default=5)
    a=p.parse_args()
    rows=[r for r in data() if r['first10']!=None and (r['fall'] or a.all10)]
    path=OUT/a.run
    path.mkdir(parents=True,exist_ok=False)
    if a.save:(path/'traces').mkdir()
    setup=dict(args=sys.argv[1:],source=hashlib.sha256(Path(__file__).read_bytes()).hexdigest(),started=time.time(),model=hashlib.sha256(Path(a.model).read_bytes()).hexdigest(),baseline=json.loads((TRAIN/'complete.json').read_text())['sha256'])
    setup['args'][setup['args'].index('--model')+1]='<local>'
    (path/'design.json').write_text(json.dumps(setup,indent=1))
    tasks=[(r,j,k,l,a.save) for r in rows for j in a.delays for k in a.durations for l in a.schemes]
    count={}
    src={key(r):r for r in rows}
    with (path/'stats.jsonl').open('x') as f,mp.get_context("spawn").Pool(a.workers,init,(a.model,path)) as pool:
        for row in pool.imap(job,tasks,chunksize=4):
            f.write(json.dumps(row,separators=(',',':'),allow_nan=False)+'\n')
            for m in ('all',row['kind']):
                k='%s/%s/%s/%s'%(row['delay'],row['duration'],row['mode'],m)
                c=count.setdefault(k,Counter())
                c.update(n=1,fall=int(row['fall']),passed=int(row['success']),hard=int(bool(row['hard'])),new=int(row['fall'] and not src[key(row)]['fall']))
    result=dict(seconds=time.time()-setup['started'],n=len(tasks),sha256=hashlib.sha256((path/'stats.jsonl').read_bytes()).hexdigest(),totals=count)
    (path/'complete.json').write_text(json.dumps(result,indent=1))
    print(result['seconds'],result['n'])
    for k,c in count.items():
        if k.endswith('/mat') or k.endswith('/all'): print(k,c)
if __name__=='__main__':main()
