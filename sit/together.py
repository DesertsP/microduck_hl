from .motion import *
def code():
    return (HERE/'transfer.c').read_text().replace('if(!s[985] && j>=gains[0]','''double knee=.5*(o[9]-o[18]);
    int conditioned=gains[0]<0;
    int slow=(j<=17?knee>.54:j<=19?knee>.30:knee>.16);
    if(!s[985] && (!conditioned||slow) && j>=fabs(gains[0])''')
if __name__=='__main__':
    cfg={'stock':[0]*6}
    for n,dt in [(14,10),(-14,10),(-14,15),(-17,10)]:
        cfg[f's{n}_{dt}']=[n,.03,.12,-.12,-.08,dt]
    cfg['hip']=[-14,.03,.115,0,0,12]
    cfg['strong']=[-14,.03,.17,-.14,-.085,13]
    launch('together',keys_for('nndev'),cfg,code(),8,'unified')
