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
    int want=wake_b(o,a);
    if(!a[35])a[30]=0.;
    if(want && a[30]==0.){
        /* First movement intervention. Both terms are internal q09
         * estimates. Raw command saturation has little yaw headroom.
         * If declined, preserve q09 until the movement is re-armed. */
        double steer=k[3]*(.18-4.*s[160]-.18*s[161]);
        int yaw=!s[590] && (fabs(steer)>k[0] || fabs(s[168])>k[10]);
        /* Reject after a recent large lean even if the current trunk
         * looks upright. a[107] decays in the same sensor-side observer. */
        int veto=a[109]==1. && (yaw || a[107]>k[11]*k[11]);
        a[30]=veto?-1.:1.;
    }
    if(want && a[30]>0.){a[22]=218.+fabs(k[7]);a[31]=(a[109]==3.);}
    if(!a[35] && a[22]>fabs(k[7]))a[22]=fabs(k[7]);
    if(a[22]<=0.){a[0]=a[23]=a[24]=a[25]=0.;return APPLIED;}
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
    /* Dampen a burst of actuator lag during a rapid rotation, while
     * keeping the rescue engaged. Do not suppress the first rescue frame. */
    FootB l=foot_b(o,0),r=foot_b(o,1);
    double phase=clip1((r.down-l.down)*.08,1.);
    double next=clip1((b[3]+b[12])*2.25,1.);
    double req=((a[109]==2. || a[31]>0.)?0.:k[6])*(.75*next+.25*phase);
    a[25]+=clip1(req-a[25],.035);
    double left=fmax(0.,a[25]),right=fmin(0.,a[25]);
    b[2]+=.5*left;b[3]+=left;b[4]+=.5*left;
    b[11]+=.5*right;b[12]+=right;b[13]+=.5*right;
    double rate=o[0]*o[0]+o[1]*o[1]+o[2]*o[2],residual=0.;
    for(int j=0;j<14;j++)if(j<5 || j>=9){
        double r=o[34+j]-o[6+j]; residual+=r*r;
    }
    double surge=bound((rate-6.25)/3.,0.,1.)*bound((residual-1.21)/.48,0.,1.);
    a[23]=a[24]>0.?fmax(surge,.68*a[23]):0.;
    a[24]+=1.;
    for(int i=0;i<14;i++){
        double g=1.;
        if(i==0||i==9)g*=.5;
        double v=u[i]+a[0]*g*clip1(b[i]-u[i],k[8]);
        v+=k[9]*(v-o[34+i])*a[0];
        u[i]=o[34+i]+clip1((v-o[34+i])*(1.-a[23]*((a[109]==2. || a[31]>0.)?0.:.44)),.39);
    }
    if(allocate(u))return lockout(s,10);
    inside(s,u,1.);
    return APPLIED;
}



