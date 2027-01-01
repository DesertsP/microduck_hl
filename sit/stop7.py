from .stop5 import *
if __name__=='__main__':
    cfg={'stock':[0]*6,'parent':[0,0,0,0,0,-1],'ankle':[-.04,0,.23,-.18,1.5,10],
         'coupled':[.08,-.06,.18,-.1,1.5,10]}
    launch('stop7',keys_for('nndev')+keys_for('nnconfirm')+keys_for('nnextra'),cfg,fixed(),10,'unified')
