/* Route B. The sole estimates schedule a feedback law for the stance and
 * swing legs. Authority is zero in the ordinary q09 envelope. */
static double kb[12];
API void tune(const double*k){memcpy(kb,k,sizeof(kb));}
static int wake_b(const double *o,double *a){
    const double *k=kb;
    double w=clip1(o[2]*o[4]-o[1]*o[5],3.);
    double pred=o[3]+clip1(k[2]*w,.15);
    double smooth=.25*(pred+a[36]+a[37]+a[38]);
    a[38]=a[37];a[37]=a[36];a[36]=pred;
    int forward=o[48]>.05;
    int idle=fabs(o[48])<=.02&&fabs(o[49])<=.02&&fabs(o[50])<=.06;
    a[33]=forward?1.:(idle?a[33]:0.);
    a[34]=forward?0.:a[34]+1.;
    a[35]=a[33] && a[34]<=100.;
    double angle=o[3]*o[3]+o[4]*o[4];
    a[39]=angle>.0225?20.:a[39]-1.;
    if(!a[35]||a[39]>0. || o[1]<-1.45)return 0;
    double threshold=forward?k[0]:k[10];
    double pitch=forward?-smooth:smooth;
    if(pitch<threshold-.036)return 0;
    if(angle>k[11]*k[11])return 0;
    FootB l=foot_b(o,0), r=foot_b(o,1);
    double shift=.036*(l.reach+r.reach-12.);
    if(!forward)shift=-shift;
    return shift>k[4] && pitch+.024*clip1(shift,1.5)>threshold;
}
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
    if(wake_b(o,a))a[22]=k[6]+fabs(k[7]);
    if(!a[35] && a[22]>fabs(k[7]))a[22]=fabs(k[7]);
    if(a[22]<=0.){a[0]=0.;return APPLIED;}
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
