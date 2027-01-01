/* Cross experiment. Timing from the causal forecast, correction from B02.
   Hysteresis affects only the requested walk and its settling period.
   No command is fed back to the environment or to the scorer. */
static double g_bridge[12];

API void tune(const double*k){memcpy(g_bridge,k,sizeof(g_bridge));}
static double prediction(double*a,const double*o,const double*u){
    double x[66],f[392],y[3]={0};
    for(int i=0;i<51;i++)x[i]=o[i];
    /* Same precision for offline screen and the real controller. */
    for(int i=0;i<14;i++)x[51+i]=(double)(float)u[i];
    x[65]=1.;
    look_features(a+64,x,f);
    for(int i=0;i<392;i++){
        y[0]+=forward_pitch[i][0]*f[i];
        y[1]+=forward_pitch[i][1]*f[i];
        y[2]+=forward_pitch[i][2]*f[i];
    }
    double risk=.75*y[1]+.25*y[2];
    if(y[0]>risk)risk=y[0];
    a[29]=y[0];a[30]=y[1];a[31]=y[2];
    return risk;
}

static int eligible(double*a,const double*o){
    if(o[48]>.055)a[32]=125.;
    else if(o[48]<-.02 || fabs(o[49])>.02 || fabs(o[50])>.06)a[32]=0.;
    else if(a[32]>0.)a[32]-=1.;
    return a[32]>0.;
}

static int update(double*a,const double*o,double pred){
    const double*k=g_bridge;
    double v=o[3]+clip1(.065*(o[2]*o[4]-o[1]*o[5]),.15);
    a[25]+=.30*(v-a[25]);
    a[26]+=(pred-a[26])*k[5];
    a[27]+=.22*((o[9]-o[18])-.5*(o[8]-o[17])-a[27]);
    double risk=(1.-k[3])*a[26]-k[3]*a[25]+k[10]*a[27];
    int recent=eligible(a,o);
    int trigger=recent && risk>=k[0] && o[3]<-k[1];
    if(trigger)a[22]=k[6]+k[7];
    if(!recent && a[22]>k[7])a[22]=k[7];
    /* Temporary speed reduction and slew-limited recovery. */
    double target=trigger?1.:(a[22]>k[7]?.5:0.);
    a[23]+=bound(target-a[23],-.04,.22);
    a[0]=a[22]<=0.?0.:bound(a[22]/(k[7]+.00001),0.,1.);
    if(a[22]>0.)a[22]-=1.;
    return a[0]>.0;
}

API int adaptive(const double*p,double*s,const double*o,double*u){
    double *a=s+3800;
    const double*k=g_bridge;
    int ret=control(p,s,o,u);
    if(ret||s[0]!=NORMAL)return ret;
    a[19]+=1.;
    if(!update(a,o,prediction(a,o,u)))return APPLIED;
    if(a[20]==0.)a[21]=a[19];
    a[20]+=1.;
    double v[61],b[14];
    memcpy(v,o,sizeof(v));
    if(o[48]>.055)v[48]=bound(o[48]*(1.-a[23]*k[2]),.055,o[48]);
    stance_b(v,b);
    for(int i=0;i<14;i++){
        double g=(i>=5&&i<9)?k[9]:1.;
        double delta=k[4]*g*clip1(b[i]-u[i],k[8]);
        double z=u[i]+a[0]*delta;
        if(k[11]>0.)z+=a[0]*k[11]*clip1(o[34+i]-z,.21);
        u[i]=o[34+i]+clip1(z-o[34+i],.39);
    }
    if(allocate(u))return lockout(s,10);
    inside(s,u,1.);
    return APPLIED;
}
