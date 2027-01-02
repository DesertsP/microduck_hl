/* Bounded fore-aft feedback in a dedicated state block for either owner.
   k[0..11] onset, prediction, threshold, width, hip/knee/ankle/neck,
   decay, ramp, steering lead and feedback smoothing. */
static int project_forward(const double*p,double*s,const double*o,double*u,const double*k,int t,int seat){
    if(k[0]<0.)return 0;
    double *b=s+1861;
    // Approximate horizontal balance in mm. No force or contact information.
    static const double lever[14]={-7.18,0,39.35,-25.18,8.61,-28.07,11.77,0,0,7.18,0,-39.35,25.18,-8.61};
    double x=132.06*o[3]-6.41;
    for(int i=0;i<14;i++)x+=lever[i]*o[6+i];
    double gyro=clip1(o[1],3.);
    if(!b[2]){b[2]=1.;b[3]=x;b[5]=gyro;}
    double acc=clip1(gyro-b[5],1.6);
    b[4]+=.43*(clip1(x-b[3],6.)-b[4]);
    b[3]=x;b[5]=gyro;
    if(t<k[0])return 0;
    const double prediction=o[3]+k[1]*gyro+br[39]*clip1(x,22.)+br[40]*b[4]+br[41]*acc;
    double exposure=bound((x+br[42]*b[4]+br[43]*gyro-br[44])/br[45],0.,1.);
    b[6]=fmax(br[46]*b[6],exposure);
    b[0]=fmax(k[8]*b[0],prediction);

    double phase=bound((t-k[0]+1.)/k[9],0.,1.);
    double gate=bound((b[0]-k[2])/k[3],0.,1.);
    if(!seat)phase*=bound((br[24]-t)/7.,0.,1.);
    b[1]+=k[11]*(gate-b[1]);
    double amp=b[1]*phase*bound((o[3]+.10)/.10,0.,1.);
    // Recenter under the head before a possible impulse. No force clock.
    double weight=phase*bound((o[3]+.07)/.06,0.,1.)*bound((.20-fabs(o[4]))/.14,0.,1.);
    weight*=bound((.38-(o[9]-o[18])*.5)/.18,0.,1.);
    double rate=clip1(o[1],2.);
    double risk=bound((o[3]+.07*rate-.03)/.095,0.,1.);
    double pulse=phase*b[6];
    weight*=1.-br[47]*bound((-o[3]-.085*rate-.015)/.065,0.,1.);
    if(pulse<1.e-6 && amp<1.e-6 && weight<1.e-6)return 0;
    const double pose[14]={.064,-.265,.068,.033,.088,-.125,-.079,-.041,-.013,-.016,.141,.041,.153,-.027};
    for(int i=0;i<14;i++){
        int axis=i>=9?i-9:i;
        int sign=i>=9?-1:1;
        double mix=(axis<2?br[27]:axis<=4?br[26]:br[28]);
        if(!seat)mix*=br[35];
        // Fade neutral correction as the rescue action takes ownership.
        double w=weight*(1.-br[29]*risk);
        u[i]+=w*mix*(pose[i]-u[i]);
        if(axis>=2 && axis<=4){
            u[i]+=sign*pulse*br[48+axis-2];
            u[i]+=sign*(w*br[30+axis-2]+amp*k[4+axis-2]);
            u[i]+=sign*weight*clip1(br[36+axis-2]*rate,.17);
            u[i]+=amp*k[10]*clip1(u[i]-o[34+i],.24);
        }
        if(i==5)u[i]+=pulse*br[51]+amp*k[7]+w*br[33];
        if(i==6)u[i]+=w*br[34];
    }
    if(seat){
        const double*q=p+(int)p[(int)p[5]];
        if(bounded_motion(q,o,u))return lockout(s,18);
        inside(s,u,q[5]);
    }else{
        for(int i=0;i<14;i++)u[i]=o[34+i]+clip1(u[i]-o[34+i],p[164]);
        if(allocate(u))return lockout(s,35);
        inside(s,u,1.);
    }
    return 0;
}
API int brake_transfer(const double *seat,double *walk){
    if(!seat||!walk||seat==walk||seat[1860]!=300.||walk[1860]!=0.||seat[0]==LOCKOUT||!seat[902]||br[12]<0.)return 0;
    walk[1860]=1.;
    walk[1861]=seat[1861]*br[25];walk[1862]=seat[1862]*br[25];
    for(int i=2;i<7;i++)walk[1861+i]=seat[1861+i];
    return 1;
}
API int duck_action(const double*p,double*s,const double*o,double*u,int flags,int slot){
    int t=s[900]?(int)s[901]:-50;
    int rc=brake_parent_action(p,s,o,u,flags,slot);
    if(rc||slot!=SITSTAND||t<100||t>=300)return rc;
    s[1860]=t+1.;
    return project_forward(p,s,o,u,br,t-100,1);
}
API int candidate(const double*p,double*s,const double*o,double*u){
    int rc=brake_parent_walk(p,s,o,u);
    if(rc || s[0]!=NORMAL || s[1860]<=0.)return rc;
    int age=(int)s[1860]-1;
    if(age>=br[24] || fabs(o[48])+fabs(o[49])+fabs(o[50])>1.e-6){s[1860]=0.;return rc;}
    s[1860]++;
    return project_forward(p,s,o,u,br+12,age,0);
}
