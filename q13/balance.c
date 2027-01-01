/* Capture during the sit slot. Only one action owner. Never invoke a second
   controller or recovery state machine. Share the pure C emergency primitive
   with the impulse solver. */
static int student(const double*p,double*s,const double*o,double*u,int flags,int slot){
    int t=s[900]?(int)s[901]:-50;
    int rc=inner(p,s,o,u,flags,slot);
    if(rc || slot!=SITSTAND || t<116 || t>=300)return rc;
    int j=t-100;
    double *a=s+1750;
    const double *k=params+40;
    double x[61];memcpy(x,o,sizeof(x));x[48]=x[49]=x[50]=0.;
    double pitch=o[3]+k[2]*clip1(o[1],2.5);
    double roll=o[4]-k[2]*clip1(o[0],2.5);
    double risk=sqrt(pitch*pitch+roll*roll);
    double tilt=sqrt(o[3]*o[3]+o[4]*o[4]);
    double knee=.5*(o[9]-o[18]);
    int back=pitch<0.;
    double threshold=back?k[0]:k[1];
    double slope=o[3]*o[1]-o[4]*o[0];
    track_r(a+30,o);
    if(!a[0] && j>=(int)k[3] && j<177 && tilt>k[4] && slope>k[5] &&
        knee<k[6] && risk>threshold){
        a[0]=j+1;a[1]=back?1.:-1.;a[30+17]=0.;
    }
    if(!a[0])return rc;
    int age=j+1-(int)a[0];
    if(age>(int)k[7])return rc;
    double v[14];emergency(x,v);
    double *b=a+30;
    if(k[13]>0.){
        double h[14];memcpy(h,v,sizeof(h));
        b[3]=age;stride_r(b,x,h,gains_r);
        for(int i=0;i<14;i++)v[i]+=k[13]*(h[i]-v[i]);
    }
    double gain=bound((k[7]-age)/k[8],0.,1.);
    for(int i=0;i<14;i++){
        int head=i>=5&&i<=8;
        double target=v[i]+(v[i]-o[34+i])*(head?k[11]:k[10]);
        double z=u[i]+gain*(head?k[12]:k[9])*(target-u[i]);
        u[i]=o[34+i]+clip1(z-o[34+i],k[14]);
    }
    const double*q=p+(int)p[(int)p[5]];
    if(bounded_motion(q,o,u))return lockout(s,18);
    inside(s,u,q[5]);
    return APPLIED;
}
