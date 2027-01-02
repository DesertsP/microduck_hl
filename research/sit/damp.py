from .mapfit import *
def base():
    return source(.0005).split('#define STAGES')[0]
def samples():
    meta=json.loads((HERE/'guarded.json').read_bytes())
    return [tuple(k) for i,(k,g) in enumerate(meta) if g['parent'][0] or i%23==0]
if __name__=='__main__':
    cfg={'stock':[0]*6,'parent':[0,0,0,0,0,-1]}
    for side in [1,2]:
        for i,(h,k,a,n) in enumerate([(0,0,.25,0),(.12,-.1,-.10,.2),(-.1,.15,.15,0),
         (.1,.1,.22,.16),(.2,0,0,.2),(-.15,0,0,0),(.1,-.05,-.24,0),(0,0,0,-.24),
         (.20,-.17,-.13,-.15),(-.2,.2,.25,.25),(0,-.2,0,0),(0,.2,0,0)]):
            cfg[f'{side}-{i}']=[h,k,a,n,.065,side]
    launch('damp',samples(),cfg,base()+(HERE/'damp.c').read_text(),9,'unified')
