from .tighter import *
from .teacher import launch_nn
if __name__=='__main__':
    keys=list(panel(10020000,24))
    launch_nn('nnextra',keys,'unified')
    cfg={'stock':[0]*6,'parent':[0,0,0,0,0,1],
         't13':[1,1,.104,.034,.04,.055],
         't03':[.8,1,.098,.034,.04,.055],
         'hybrid':[.85,1.2,.1,.04,.05,.055],
         'delay':[.8,1,.1,.034,.06,.07]}
    launch('extra',keys,cfg,shape(),9,'unified')
