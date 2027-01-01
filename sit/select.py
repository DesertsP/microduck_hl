from .motion import *
if __name__=='__main__':
    cfg={'stock':[0]*6,'early':[0,0,0,0,0,1],
         'both':[.05,-.07,-.19,0,9,4],'back':[.05,-.07,-.19,0,9,2],
         'front':[.05,-.07,-.19,0,9,3]}
    launch('select',keys_for('nndev')+keys_for('nnconfirm'),cfg,(HERE/'settle.c').read_text(),10,'unified')
