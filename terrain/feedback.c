/* T02: isolated analytic correction. Only the 61-float observation, our own
   causal state and the unmodified q09 action are read. No teacher at runtime. */
static double cfgF[12];
API void tune(const double*k){memcpy(cfgF,k,sizeof(cfgF));}
API int adaptive(const double*p,double*s,const double*o,double*u){
    double*a=s+3800,*k=cfgF;
    int ret=control(p,s,o,u);
    if(ret || s[0]!=NORMAL)return ret;
    double omega=o[2]*o[4]-o[1]*o[5];
    double z=fabs(o[3]+clip1(.07*omega,.16));
    for(int i=7;i>=1;i--){z+=a[21+i];a[22+i]=a[21+i];}
    a[22]=fabs(o[3]+clip1(.07*omega,.16));
    double risk=bound((z*.125-k[0])/.018,0.,1.);
    /* T03 requires a confirmed pitch excursion as well as sustained risk.
       Do not wake on an isolated high angular rate. After entry retain
       authority through recovery until the original decay completes. */
    if(k[6]>0. && a[0]==0. && fabs(o[3])<k[6])risk=0.;
    a[0]+=clip1(risk>a[0]?risk-a[0]:-a[0]*k[3],.5);
    a[19]+=1.;
    if(a[0]<.005){a[0]=0.;return APPLIED;}
    if(a[20]==0.)a[21]=a[19];
    a[20]+=1.;
    double v[65];
    memcpy(v,o,51*sizeof(double));
    v[5]+=1.;
    memcpy(v+51,u,14*sizeof(double));
    for(int i=0;i<14;i++){
        int j=i>=9?i-9:i;
        if(k[2]==1. && (j<2 || j>4))continue;
        if(k[2]==2. && (j<2 || j>3))continue;
        const double*g=feedback[i];
        double proposal=g[65];
        for(int h=0;h<65;h++)proposal+=g[h]*v[h];
        double change=a[0]*k[1]*clip1(proposal-u[i],k[4]);
        a[1+i]+=clip1(change-a[1+i],k[5]);
        u[i]+=a[1+i];
        if(k[7]>0.)u[i]=o[34+i]+clip1(u[i]-o[34+i],k[7]);
    }
    if(allocate(u))return lockout(s,10);
    inside(s,u,1.);
    return APPLIED;
}
