"""Does waiting until rising motion has settled protect non-push cases?"""
from .screen import *
from .crosscheck import ranked
def candidates():
    prev=json.loads((OUT/'isolate01/plan.json').read_bytes())['options']
    v=ranked('pulse01',[4,5])
    extra=[0.,0.,0.,4.,3.,6.,12.,.72,0.,0.,0.,0.,0.]
    raw={n:prev[n]+extra for n in ['A13','B11']}
    raw.update(v)
    out={}
    for name,k in raw.items():
        for j in [104,146]:
            out[name+'t'+str(j)]=[j]+k[1:]
        a=k.copy()
        a[26:39]=[0.]*13
        a[0]=64
        out[name+'r']=a
    return out
def keys():
    rng=np.random.default_rng(751430)
    rows=read('bank03',OUT)
    return [k for k,g in rows if g['student']['fall']or rng.random()<(0.44 if len(k)>7 else .12)]
if __name__=='__main__':run('phase01',keys(),candidates(),int(sys.argv[1]),ref='bank03',module='reflex3.c')
