from .damp import *
if __name__=='__main__':
    cfg={'stock':[0]*6,'parent':[0,0,0,0,0,-1]}
    for i,wave in enumerate([(.12,-.1,-.1,.2),(.20,0,0,.2),(.16,-.12,-.1,.28),(.2,-.06,-.12,.12)]):
        for factor in (.65,1,1.4):
            for tau in (.035,.09):
                cfg[f'{i}_{factor}_{tau}']=[*[v*factor for v in wave],tau,2]
    launch('damp2',samples(),cfg,base()+(HERE/'damp.c').read_text(),9,'unified')
