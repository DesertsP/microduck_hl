from .damp import *
if __name__=='__main__':
    cfg={'stock':[0]*6,'parent':[0,0,0,0,0,-1]}
    for side in (1,2):
        for i,d in enumerate([(.22,-.16,-.12,.28),(.1,-.1,-.10,0),(.25,0,0,0),
            (0,0,.28,0),(.12,0,.2,.24),(.16,.16,-.1,-.12),(0,.22,0,0),(0,0,0,.32)]):
            for sign in [-1,1]:
                cfg[f'{side}_{i}_{sign}']=[*[sign*v for v in d],14,side]
    launch('mass4',samples(),cfg,base()+(HERE/'balance4.c').read_text(),10,'unified')
