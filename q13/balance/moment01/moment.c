/* Explicit state feedback. Same physical state inputs on every platform.
 * Each bank contains onset, projection threshold, speed horizon, gyro
 * coefficient, saturation width, release duration, slew, 2 x (hip,knee,
 * ankle,neck) moments, transition, decay and support filtering. */
static int student(const double*p,double*s,const double*o,double*u,int flags,int slot){
    int t=s[900]?(int)s[901]:-50;
    int rc=duck_action(p,s,o,u,flags,slot);
    int j=t-100;
    if(rc||slot!=SITSTAND||j<12||j>195)return rc;
    static const double lever[14]={-7.18,0,39.35,-25.18,8.61,-28.07,11.77,0,0,7.18,0,-39.35,25.18,-8.61};
    double x=132.06*o[3]-6.41;
    for(int i=0;i<14;i++)x+=lever[i]*o[6+i];
    double *a=s+1650;
    if(j==12)a[0]=x;
    double dx=clip1(x-a[0],5.);
    a[0]=x;
    a[1]+=.40*(dx-a[1]);
    double pitch=atan2(o[3],-o[5]),rate=clip1(o[1],2.);
    for(int bank=0;bank<2;bank++){
        const double *k=params+bank*20;
        if(k[0]<=0.)continue;
        double *b=a+10+bank*16;
        double sign=bank?-1.:1.;
        double prediction=x+k[2]*a[1]+k[3]*rate+k[18]*(pitch-.02);
        double excess=sign*prediction-k[1];
        if(!b[0] && j>=(int)k[0] && j<=146 && excess>0. && !a[2]){
            b[0]=j+1;a[2]=bank+1;
        }
        if(!b[0])continue;
        int age=j+1-(int)b[0];
        double gain=bound(excess/k[4],0.,1.);
        b[1]=fmax(gain,k[16]*b[1]);
        double w=bound((age-k[15])/4.,0.,1.);
        double amp=(b[1]+k[17]*(1.-b[1]))*bound((k[5]-age)/4.,0.,1.)*bound((185.-j)/10.,0.,1.);
        for(int i=0;i<4;i++){
            double correction=amp*(k[7+i]+w*(k[11+i]-k[7+i]));
            b[2+i]+=clip1(correction-b[2+i],k[6]);
            double val=b[2+i];
            if(i<3){u[i+2]+=val;u[i+11]-=val;}else u[5]+=val;
        }
    }
    if(!a[2])return rc;
    const double*q=p+(int)p[(int)p[5]];
    if(bounded_motion(q,o,u))return lockout(s,18);
    inside(s,u,q[5]);
    return APPLIED;
}
