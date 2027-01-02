"""Development prefixes with the same rescue action until protection becomes possible."""
from .predict import *
from collections import Counter
def safety_src(extra=None):
    code=model()
    s=code[:code.index('static double params_r[64];')].replace('static int save_r(', 'static int step_r(')
    fn=extra or 'static const double*protect_params(const double*k,int j){return k+24;}\n'
    return s+fn+cfile('shield')+code[code.index('static double params_r[64];'):]
def anchor_source():
    code=safety_src().replace('int rc=step_r(p,s,o,u,k);','s[3500]++;int rc=step_r(p,s,o,u,k);')
    code=code.replace('return protect_r(s,o,u,g,a[2]);','''if(!s[3501]){
        s[3501]=s[3500];s[3502]=sector;s[3503]=sign;s[3504]=tilt;
        s[3505]=magnitude;s[3506]=s[3304];s[3507]=s[3305];s[3508]=s[3300];
    }
    return rc;''')
    return locked(code,FORECAST+[.305,.21])
def setup(src):
    global scene
    scene=Lab(source=src,walk=False)
def locate(item):
    c,b,z=item
    y,q,_,s,*_=scene.simulate(c,'test')
    assert sha(y.tobytes())==z['hash']
    if not s[3501]:return None
    t=int(s[3501])-1
    return [c,b,z,t,s[3502:3509].tolist()]
def anchors(name,workers=7):
    if name=='forecast':
        rows=read('sector')
        trials=[(c,r['full_base'],f['full_test']) for (c,r),(cc,f) in zip(rows,read(name)) if c==cc and f['full_test']['trigger']]
    else:trials=[(c,r['full_base'],r['full_test']) for c,r in read(name) if r['full_test']['trigger']]
    print(name,len(trials),flush=True)
    with ProcessPoolExecutor(workers,initializer=setup,initargs=(anchor_source(),)) as pool:
        results=[r for r in pool.map(locate,trials,chunksize=5) if r]
    with gzip.open(OUT/name/'anchors.json.gz','xb') as f:f.write(dump(results).encode())
    print('anchors',len(results),Counter((int(a[0]),b['fall'],z['fall']) for c,b,z,t,a in results),flush=True)
def anchor_rows(names):
    out=[]
    for name in names:
        with gzip.open(OUT/name/'anchors.json.gz') as f:out+=json.load(f)
    return out
if __name__=='__main__':
    anchors('forecast',4)
    while not (OUT/'develop/end.json').exists():time.sleep(5)
    anchors('develop',9)

