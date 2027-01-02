from .dist6 import *
def early():
    c=(HERE/'dist6.c').read_text()
    return base()+c[:c.index('    if(j==20)')].replace('j<20','j<18')+'''
    if(j==18 && o[3]>.07)s[920]=1;
    if(!s[920]||j>=44)return rc;
    for(int i=0;i<4;i++){
        double*v=s+921+i;
        *v+=clip1((j<18+gains[4]?gains[i]:0.)-*v,.10);
        if(i==3)u[5]+=*v;else {u[2+i]+=*v;u[11+i]-=*v;}
    }
    '''+c[c.index('s[984]++;'):]
if __name__=='__main__':
    xy,rows,x=data()
    keys=[tuple(k) for i,(k,g) in enumerate(rows) if xy[i,0,18,3]>.07 and x[i]<30 and (g['parent'][0] or i%8==0)]
    cfg=controls()
    rng=np.random.default_rng(206)
    for i in range(76):
        cfg[f'e{i}']=[*np.round(rng.uniform([-.25,-.25,-.3,-.25],[.27,.29,.31,.27]),3),int(rng.choice([3,5,7,10])),1]
    print(len(keys),flush=True)
    launch('early6',keys,cfg,early(),16,'unified')
