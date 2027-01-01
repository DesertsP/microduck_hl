from .motion import *
if __name__=='__main__':
    keys=keys_for('nndev')
    cfg={'stock':[0]*6}
    for g in (0,.6,.95):
        for last in (10,28,65):
            cfg[f'r{g}-{last}']=[0,1,g,.45,last,1]
    cfg['both']=[1,.95,.95,.45,55,1]
    launch('motion2',keys,cfg,fit(.002,1,True),12,'unified')
