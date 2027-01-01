from .v5 import *
def paired():
    return fixed().replace('if(!s[931])return APPLIED;', '''
    if(j>=22 && j<=40 && x< -gains[2] && !s[936])s[936]=j+1;
    if(!s[931]&&!s[936])return APPLIED;
    if(s[936] && (j+1-s[936]>=gains[3]||x> -7.))s[937]=1;
    const double back[4]={.132,-.074,-.266,-.103},front[4]={-.04,0,.23,-.18};
    double b=s[936]&&!s[937]?gains[0]:0.;
    ''').replace('amp*gains[i]', 'amp*front[i]*gains[1]+b*back[i]')
if __name__=='__main__':
    rows,x,t,a=dev()
    z=x+1.5*np.clip(np.diff(x,prepend=x[:,:1],axis=1),-4,4)
    ix=(t>0)|(x[:,22:41].min(1)<-14.99)|(z[:,15:150].max(1)>9.99)
    keys=[tuple(k) for i,(k,g) in enumerate(rows) if ix[i]]
    cfg={'stock':[0]*6,'parent':[0,0,0,0,0,-1]}
    for i,(b,h,d) in enumerate([(1,16,6),(.7,16,6),(1,18,6),(1,15,6),(1.2,16,8),(.85,17,10),(0,16,6)]):
        for f in [0,1]:
            cfg[f'm{i}-{f}']=[b,f,h,d,1.5,10]
    print(len(keys),flush=True)
    launch('pair5',keys,cfg,paired(),15,'unified')
