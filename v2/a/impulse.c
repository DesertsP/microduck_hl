/* V2 A. Causal pitch forecast and bounded corrective transition.
   k[0] threshold radians, [1] derivative horizon, [2] action blend,
   [3] authority, [4] slew, [5] decay, [6] min duration, [7] axis set,
   [8] sign +1 correct backward only, [9] slope filter, [10:12] reserved. */
static double cfgA[12];
API void tune(const double*k){memcpy(cfgA,k,sizeof(cfgA));}
API int adaptive(const double*p,double*s,const double*o,double*u){
    double*a=s+3800,*k=cfgA;
    int ret=control(p,s,o,u);
    if(ret || s[0]!=NORMAL)return ret;
    double omega=o[2]*o[4]-o[1]*o[5];
    double z=o[3]+clip1(k[1]*omega,.3);
    for(int i=5;i>=1;i--){z+=a[21+i];a[22+i]=a[21+i];}
    a[22]=o[3]+clip1(k[1]*omega,.3);
    a[19]+=1.;
    int danger=(-z/6.>=k[0] || (k[8]<1. && z/6.>=k[0]));
    if(danger)a[28]=k[6]+1.;
    if(a[28]>0.){a[0]=1.;a[28]-=1.;}
    else a[0]*=1.-k[5];
    if(a[0]<.005){a[0]=0.;return APPLIED;}
    if(a[20]==0.)a[21]=a[19];
    a[20]+=1.;
    double v[65];
    memcpy(v,o,51*sizeof(double));
    v[5]+=1.;
    memcpy(v+51,u,14*sizeof(double));
    for(int i=0;i<14;i++){
        int j=i>=9?i-9:i;
        if(k[7]==1. && (j<2 || j>4))continue;
        if(k[7]==2. && (j<2 || j>3))continue;
        const double*g=feedback[i];
        double proposal=g[65];
        for(int h=0;h<65;h++)proposal+=g[h]*v[h];
        double change=a[0]*k[2]*clip1(proposal-u[i],k[3]);
        a[1+i]+=clip1(change-a[1+i],k[4]);
        u[i]+=a[1+i];
        u[i]=o[34+i]+clip1(u[i]-o[34+i],.39);
    }
    if(allocate(u))return lockout(s,10);
    inside(s,u,1.);
    return APPLIED;
}
