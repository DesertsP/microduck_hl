from .mass5 import *
if __name__=='__main__':
    cfg={'stock':[0]*6,'parent':[0,0,0,0,0,-1],'V3':[0,0,0,0,0,1],
        'back':[0,1,1,7,13,2],'fast':[0,1.3,0,8,13,2],
        'both':[.7,1,1,9,13,2],'tight':[.5,1.15,1,10,15,2]}
    launch('mass6',keys_for('nnextra'),cfg,build(),10,'unified')
