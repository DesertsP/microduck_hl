/* Explicit state feedback. Same physical state inputs on every platform.
 * Each bank contains onset, projection threshold, speed horizon, gyro
 * coefficient, saturation width, release duration, slew, 2 x (hip,knee,
 * ankle,neck) moments, transition, decay and support filtering. */
static int inner(const double*p,double*s,const double*o,double*u,int flags,int slot){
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
    
    /* A four-sample quiet interval alone shouldn't release into a developing
       overturn. Pause the fade and briefly restore gain if motion returns. */
    double duration=k[7];
    double slack=duration-age;
    double speed=sqrt(o[0]*o[0]+o[1]*o[1]);
    if(k[15]>0.){
        if(!a[5]&&age>=duration-k[8]){
            int quiet=tilt<k[16]&&speed<k[17]&&knee<.40;
            a[3]=quiet?a[3]+1.:0.;
            if(a[3]>=k[18])a[5]=1.;
            if(!a[5]&&a[4]<k[15])a[4]+=1.;
        }
        slack+=a[4];
        if(k[19]>0. && slack<0. && j<183 && risk>threshold*k[19] && slope>k[5] && !a[6]){
            a[6]=1.;a[0]=j+1;a[3]=a[4]=a[5]=0.;age=0;slack=duration;
            a[30+17]=0.;
        }
    }
    if(slack<0.)return rc;
    
    double v[14];emergency(x,v);
    double *b=a+30;
    if(k[13]>0.){
        double h[14];memcpy(h,v,sizeof(h));
        b[3]=age;stride_r(b,x,h,gains_r);
        for(int i=0;i<14;i++)v[i]+=k[13]*(h[i]-v[i]);
    }
    double gain=bound(slack/k[8],0.,1.);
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
