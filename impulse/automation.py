"""Automatic mission slew parameters. Retain body-frame user input for manual mode."""
from .verify import *
from .recovery import *
from .resume_search import meets
def auto(src,spec=None):
    decl='''static double auto_r[3];
API void automatic_r(const double*q){memcpy(auto_r,q,sizeof(auto_r));}
''' if spec is None else 'static const double auto_r[3]={'+','.join(map(str,spec))+'};\n'
    return src.replace('static int manage_r(',decl+'static int manage_r(').replace('kind==AUTO_R?24.:32.','kind==AUTO_R?auto_r[0]:32.').replace('kind==AUTO_R?.76:.90','kind==AUTO_R?auto_r[1]:.90').replace('kind==AUTO_R?.72:1.','kind==AUTO_R?auto_r[2]:1.')
def boot(src):
    global lab
    lab=Sequence(src)
    lab.dll.automatic_r.argtypes=[ct.c_void_p];lab.dll.automatic_r.restype=None
def run_one(job):
    c,k,param=job
    q=np.array(param,'d')
    lab.dll.automatic_r(q.ctypes.data)
    a,_=entry(c,k,'ok','test',lab)
    return c,k,param,a
def test(name,cases,gains,workers=6):
    src=auto(release())
    folder=OUT/name;folder.mkdir(exist_ok=False)
    (folder/'design.json').write_text(dump(dict(cases=cases,gains=gains,source=sha(src.encode()))))
    begin=time.time();logs=[]
    with ProcessPoolExecutor(workers,initializer=boot,initargs=(src,)) as p,gzip.open(folder/'pairs.jsonl.gz','xb') as f:
        for q in gains:
            rows=list(p.map(run_one,[(c,k,q) for c,k in cases],chunksize=3))
            for r in rows:f.write((dump(r)+'\n').encode())
            record=[sum(z['relapse']>=0 for c,k,a,z in rows),sum(meets(c,k,z) for c,k,a,z in rows)]
            logs.append(record)
            print(q,len(cases),record,round(time.time()-begin),flush=True)
    (folder/'end.json').write_text(dump(dict(summary=logs,episodes=len(cases)*len(gains),sha256=sha((folder/'pairs.jsonl.gz').read_bytes()))))
def study():
    data=read('validate_return')
    trials=[(c,k) for c,k,f,z in data if k==2 and z['test']['walk']>=0 and (z['test']['relapse']>=0 or c[0]%4==1)]
    test('automatic',trials,[[t,v,w] for t in [16,28,38] for v,w in [(.7,.5),(.8,.5),(.9,.65),(1.,.55),(.75,.94)]],5)
if __name__=='__main__':study()

