/* Route B. The sole estimates schedule a feedback law for the stance and
 * swing legs. Authority is zero in the ordinary q09 envelope. */
static double kb[12];
API void tune(const double*k){memcpy(kb,k,sizeof(kb));}
API int screen_b(const double*o,int n){
    double a[296]={0};
    for(int i=0;i<n;i++)if(wake_b(o+51*i,a))return i;
    return -1;
}
static void stance_b(const double*o,double b[14]){
    double z[24];phase_b(o,z);
    for(int j=0;j<14;j++)b[j]=0.;
    for(int i=0;i<24;i++){
        const double *m=gain_b+i*52*14;
        if(!z[i])continue;
        for(int h=0;h<52;h++){
            double v=(h==51?1.:o[h])*z[i];
            for(int j=0;j<14;j++)b[j]+=v*(*m++);
        }
    }
}
API int adaptive(const double*p,double*s,const double*o,double*u){
    double *a=s+3800;
    const double *k=kb;
    int ret=control(p,s,o,u);
    if(ret||s[0]!=NORMAL)return ret;
    a[19]+=1.;
    if(wake_b(o,a))a[22]=218.+fabs(k[7]);
    if(!a[35] && a[22]>fabs(k[7]))a[22]=fabs(k[7]);
    if(a[22]<=0.){a[0]=a[23]=0.;return APPLIED;}
    if(!a[20])a[21]=a[19];
    a[20]+=1.;
    a[0]=k[5]*bound(a[22]/(fabs(k[7])+.0001),0.,1.);
    a[22]-=1.;
    double b[14];
    if(o[48]>.05 && !s[590]){
        double x[51];memcpy(x,o,sizeof(x));
        /* Share the straight regulator's estimated heading, no absolute yaw. */
        x[50]+=clip1(k[3]*(.18-4.*s[160]-.18*s[161]),.80);
        stance_b(x,b);
    }else stance_b(o,b);
    /* Retract the advanced foot while its lift is ending. Estimate the
     * upcoming gait phase from measured position and near-term targets;
     * use equal opposite hip and ankle action to preserve sole pitch. */
    FootB l=foot_b(o,0),r=foot_b(o,1);
    double target[20];
    for(int i=0;i<6;i++)target[i]=o[i];
    for(int i=0;i<14;i++)target[6+i]=.65*b[i]+.35*o[34+i];
    FootB tl=foot_b(target,0),tr=foot_b(target,1);
    double shift=(.6*(tl.reach-tr.reach)+.4*(l.reach-r.reach))/40.;
    double raised=(.45*(tr.down-tl.down)+.55*(r.down-l.down))/10.;
    double demand=clip1(shift,1.)*bound(raised*shift+.15,0.,1.);
    a[23]+=clip1(k[6]*demand-a[23],.038);
    double lhip=fmax(0.,a[23]),rhip=fmin(0.,a[23]);
    b[2]+=lhip;b[4]-=lhip;
    b[11]+=rhip;b[13]-=rhip;
    for(int i=0;i<14;i++){
        double g=1.;
        if(i==0||i==9)g*=k[1];
        double v=u[i]+a[0]*g*clip1(b[i]-u[i],k[8]);
        v+=k[9]*(v-o[34+i])*a[0];
        u[i]=o[34+i]+clip1(v-o[34+i],.39);
    }
    if(allocate(u))return lockout(s,10);
    inside(s,u,1.);
    return APPLIED;
}


