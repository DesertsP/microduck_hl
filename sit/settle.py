from .motion import *
from .review import read
def dev():
    out=[]
    for name,net in [('brake','nnconfirm'),('together','nndev')]:
        p,rows=read(name)
        assert p['keys']==nn(net)[0]['keys']
        for i,(key,g) in enumerate(rows):
            if g['stock']['fall'] or i%19==0 or any(v['fall'] for v in g.values()):
                out.append(tuple(key))
    return out
if __name__=='__main__':
    cfg={'stock':[0]*6,'early':[0,0,0,0,0,1]}
    for i,v in enumerate([(.2,-.15,-.08,.18),(.29,-.25,-.22,.28),(.2,0,0,0),(.12,-.12,-.08,0),
                          (-.18,.12,.08,-.2),(.14,.12,.1,.1),(.05,-.07,-.19,0),(.15,-.15,.1,.2)]):
        for t in [9,17]:cfg[f'p{i}_{t}']=[*v,t,4]
    launch('settle',dev(),cfg,(HERE/'settle.c').read_text(),9,'unified')
