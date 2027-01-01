from .damp import *
def active():
    xs=np.load(CACHE/'guard.npz')['x']
    meta=json.loads((HERE/'guarded.json').read_bytes())
    return [tuple(k) for i,(k,g) in enumerate(meta) if xs[i,0,0,3]>.084 and (g['parent'][0] or i%7==0)]
if __name__=='__main__':
    cfg={'stock':[0]*6,'parent':[0,0,0,0,0,-1]}
    for start in [3,11,17]:
        for i,v in enumerate([(.1,-.1,-.08,0),(.16,0,0,0),(0,0,.2,0),(0,.17,0,0),(0,0,0,.25),
                              (.1,0,.08,.18),(.08,.05,-.15,-.15)]):
            for sign in [-1,1]:
                cfg[f'{start}_{i}_{sign}']=[*[x*sign for x in v],start,10]
    launch('front',active(),cfg,base()+(HERE/'front.c').read_text(),10,'unified')
