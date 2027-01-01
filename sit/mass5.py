from .tighter import *
def build():
    v3=(HERE/'confirm3/assist.c').read_text().replace('static int assist(', 'static int prior(')
    # V2 baseline only checks the enable flag. Replace the V3 constants in prior.
    i=v3.index('static int prior(')
    a=v3[i:]
    for j,val in enumerate([.85,1.2,.10,.04,.05,.055]):
        a=a.replace(f'gains[{j}]',str(val))
    return v3[:i]+a+(HERE/'mass.c').read_text()
if __name__=='__main__':
    cfg={'stock':[0]*6,'parent':[0,0,0,0,0,-1],'V3':[0,0,0,0,0,1]}
    for side in [(1,0),(0,1),(1,1)]:
        for g,lead,lo,hi in [(1,1,7,13),(.7,1,9,16),(1.3,2,10,16),(1.3,0,8,13),(1.65,1,11,18)]:
            cfg['v'+str(len(cfg))]=[side[0]*g,side[1]*g,lead,lo,hi,2]
    launch('mass5',selected(),cfg,build(),9,'unified')
