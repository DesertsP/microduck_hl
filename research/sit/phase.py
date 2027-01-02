from .motion import *
def variant():
    src=fit(.002,1,True)
    return src.replace('if(j<0 && !gains[0])return APPLIED;', '''if(j<0)return APPLIED;
    int phase=j-(int)gains[0];
    if(phase<0)phase=0;''').replace('j>=edge','phase>=edge').replace('double blend=j<0?1.:bound((gains[4]+20.-j)/20.,0.,1.);','''double blend=gains[1]*bound((gains[4]+12.-j)/12.,0.,1.);
        if(gains[5]==2 && i>=5 && i<=8)blend=0.;
        if(gains[5]==3 && !(i==2||i==3||i==4||i==11||i==12||i==13))blend=0.;''')
if __name__=='__main__':
    cfg={'stock':[0]*6}
    for lag in (0,1,2):
        for weight in (.25,.5,.75):
            cfg[f'{lag}_{weight}']=[lag,weight,1,.5,16,1]
    for mode in [2,3]:
        cfg[f'legs{mode}']=[0,.5,1,.5,16,mode]
    launch('phase',keys_for('nndev'),cfg,variant(),10,'unified')
