from .damp import *
def render():
    return base()+(HERE/'combine.c').read_text()
if __name__=='__main__':
    cfg={'stock':[0]*6,'parent':[0,0,0,0,0,1],
         'front':[1,0,.085,.034,.09,1],'back':[0,1.4,.085,.034,.09,1],
         'both':[1,1.4,.085,.034,.09,1],'mild':[.8,1,.09,.043,.09,1]}
    launch('combined',keys_for('nndev')+keys_for('nnconfirm'),cfg,render(),10,'unified')
