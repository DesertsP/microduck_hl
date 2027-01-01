/* Append to verified controller.c for offline tests. One worker per process.
 * Scalar gains: hip, knee, ankle, onset (frames), attenuation, rate lead (s).
 * No simulation inputs are read. */
static double gains[6];
API void configure(const double *g){memcpy(gains,g,sizeof(gains));}
static int assist(const double *p,double *s,int t,const double *o,double *u){
    int j=t-100;
    if(j<0 || j>=70 || gains[4]==0.)return APPLIED;
    double w=bound((j-gains[3]+1.)/7.,0.,1.)*bound((63.-j)/15.,0.,1.);
    double trend=atan2(o[3],-o[5])+gains[5]*clip1(o[1],2.);
    double bend=clip1((o[9]-o[18])*.5,.6);
    double effort=bound((o[37]-o[9])-(o[46]-o[18]),-.3,.3);
    double knee_rate=clip1((o[23]-o[32])*.5,3.);
    double risk=bound((.043-trend)*9.,0.,1.);
    if(gains[4]<0.){
        /* Anticipate loss of forward momentum during extension. */
        double ref=.035+.090*bound((21.-j)/7.,0.,1.);
        risk=bound((ref-trend)*10.,0.,1.);
        w*=bound((24.-j)/6.,0.,1.);
    }
    double a=fabs(gains[4])*w*risk*bound(1.-.12*bend-.15*effort-.025*knee_rate,.85,1.15);
    for(int k=0;k<3;k++){
        double step=clip1(gains[k]*a,.08);
        s[980+k]+=clip1(step-s[980+k],.016);
        u[2+k]+=s[980+k];u[11+k]-=s[980+k];
    }
    if(a>0.)s[984]+=1.;
    const double*q=p+(int)p[(int)p[5]];
    if(bounded_motion(q,o,u))return lockout(s,18);
    inside(s,u,q[5]);
    return APPLIED;
}
API int replay(const double*p,double*s,const double*obs,double*u){
    /* o51 carries host route only, is cleared before any controller call. */
    double o[61];memcpy(o,obs,sizeof(o));
    int route=(int)o[51];o[51]=0.;
    if(s[990]){
        for(int i=0;i<14;i++)u[i]=o[34+i];
        return 0; /* model no fresh write, already a scored failure */
    }
    int status=0;
    if(route==0 || route==2){
        if(route==2&&!s[991]){
            memset(s+2048,0,2048*sizeof(double));s[991]=1.;
        }
        status=duck_step(p,s+2048,o,u,HEALTH);
    }else if(s[901]==100. && o[48]>.5){
        double g=o[3]*o[3]+o[4]*o[4]+o[5]*o[5];
        if(!(g>=.8&&g<1.2&&-o[5]>=.82*sqrt(g)))status=lockout(s,100);
        for(int i=0;i<61;i++)if(!(fabs(o[i])<1000.))status=lockout(s,100);
        for(int i=0;i<14;i++)u[i]=o[34+i];
        s[992]++;
    }else{
        int t=(int)s[901];
        status=duck_action(p,s,o,u,ACTION_READY,SITSTAND);
        if(!status && t>=100)status=assist(p,s,t,o,u);
    }
    if(status){
        s[990]=s[993]+1.;
        for(int i=0;i<14;i++)u[i]=o[34+i];
    }
    s[993]++;
    return 0;
}
