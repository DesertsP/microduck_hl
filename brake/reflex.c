/* Bounded fore-aft feedback in a dedicated state block for either owner.
   k[0..11] onset, prediction, threshold, width, hip/knee/ankle/neck,
   decay, ramp, steering lead and feedback smoothing. */
static int project_forward(const double*p,double*s,const double*o,double*u,const double*k,int t,int seat){
    if(t<k[0] || k[0]<0.)return 0;
    const double prediction=o[3]+k[1]*clip1(o[1],3.);
    double *b=s+1861;
    b[0]=fmax(k[8]*b[0],prediction);
    double gate=bound((b[0]-k[2])/k[3],0.,1.);
    double phase=bound((t-k[0]+1.)/k[9],0.,1.);
    double gain=phase*gate;
    if(!seat)gain*=bound((br[24]-t)/5.,0.,1.);
    b[1]+=k[11]*(gain-b[1]);
    if(b[1]<1.e-6)return 0;
    double amp=b[1]*bound((o[3]+.13)/.11,0.,1.);
    if(amp<1.e-6)return 0;
    for(int j=0;j<3;j++){
        u[j+2]+=amp*k[4+j];u[j+11]-=amp*k[4+j];
    }
    u[5]+=amp*k[7];
    if(k[10]!=0.){
        for(int i=0;i<14;i++)
            if(i==2||i==3||i==4||i==11||i==12||i==13)
                u[i]+=amp*k[10]*clip1(u[i]-o[34+i],.24);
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
