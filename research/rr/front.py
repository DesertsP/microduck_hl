from rr.controller import HERE, host, patch
from concurrent.futures import ProcessPoolExecutor
import json,ctypes,numpy as np
def build(prefix):
    orig=host.bridge_source()
    body=prefix+(HERE/'forward.c').read_text()
    return orig.replace("static int assist(",body+"\nstatic int assist(").replace("status=assist(","status=recover(")
def init():
    global lab
    src=build("""
static double rr_joint[3],rr_width,rr_tick;
API void params(double*k){memcpy(rr_joint,k,3*sizeof(double));rr_width=k[3];rr_tick=k[4];}
static int predict_tip(double*s,int j,const double*o){return j==rr_tick;}
""")
    with patch.object(host,'bridge_source',lambda:src):
        lab=host.Harness(host.q09_monitor(),[0]*12)
    lab.bridge.params.argtypes=[ctypes.c_void_p]
    lab.bridge.params.restype=None
def job(args):
    k,c=args
    v=np.asarray(k,dtype=float)
    lab.bridge.params(v.ctypes.data)
    b,y=lab.run(c,'candidate')
    return b['success'],b['hard']
if __name__=='__main__':
    from rr.model import items,sign,fit
    grid=[]
    for j in [26,30,34]:
        selected=fit(j,1)[0]&(sign==1)
        cases=[items[i][0] for i in np.flatnonzero(selected)]
        for n in (6,14):
            for i in range(3):
                for a in (-.28,-.12,.12,.28):
                    k=[0,0,0,n,j];k[i]=a
                    grid.extend((k,c) for c in cases)
    with ProcessPoolExecutor(9,initializer=init) as p,open('runs/front.jsonl','x') as out:
        for item,res in zip(grid,p.map(job,grid,chunksize=4),strict=True):
            print(json.dumps([*item,*res]),file=out)
