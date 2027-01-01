static const double posterior_gains[4]={.05,-.07,-.19,0};
/* Preserve the early transfer. Add a separate phase after knee extension. */
static int baseline(const double*p,double*s,int t,const double*o,double*u){
    int j=t-100;
    if(!gains[5] || j<14 || j>=165)return APPLIED;
    double pitch=atan2(o[3],-o[5]),rate=clip1(o[1],2.);
    if(!s[985] && j<=18 && pitch+.04*rate<-.03)s[985]=j+1;
    if(s[985] && j<=49){
        int age=j+1-(int)s[985];
        if(pitch+.065*rate>.048 || age>=6)s[986]=1.;
        const double q0[3]={.12,-.12,-.08};
        for(int i=0;i<3;i++){
            double*v=s+970+i;
            *v+=clip1((s[986]?0.:q0[i])-*v,.065);
            u[2+i]+=*v;u[11+i]-=*v;
        }
        s[984]++;
    }
    if(j>=27 && 1){
        double pred=pitch+.080*rate;
        if(!s[960] && j<115){
            if(1 && j<64 && pitch<-.024 && pred<-.04)s[960]=1;
            if(0 && j>=40 && pitch>.066 && pred>.085)s[960]=-1;
        }
        if(s[960]){
            double dir=s[960];
            double scale=bound((.012-dir*pred)/.065,0.,1.);
            if(dir*(pred-.018)>.025 || s[961]>=9.)s[962]=1.;
            for(int i=0;i<4;i++){
                double*v=s+963+i;
                *v+=clip1((s[962]?0.:dir*posterior_gains[i]*scale)-*v,.06);
                if(i==3)u[5]+=*v;
                else {u[2+i]+=*v;u[11+i]-=*v;}
            }
            s[961]++;s[984]++;
        }
    }
    if(!s[984])return APPLIED;
    const double*q=p+(int)p[(int)p[5]];
    if(bounded_motion(q,o,u))return lockout(s,18);
    inside(s,u,q[5]);
    return APPLIED;
}
/* Nominal first-order sagittal COM relative to mean foot geom, mm.
   Only near extension. No force, state label or ground truth input. */
static int assist(const double*p,double*s,int t,const double*o,double*u){
    if(!gains[5])return APPLIED;
    int status=baseline(p,s,t,o,u),j=t-100;
    if(status||j<14||j>128||gains[5]<0)return status;
    const double l[14]={-7.18,0,39.35,-25.18,8.61,-28.07,11.77,0,0,7.18,0,-39.35,25.18,-8.61};
    double x=132.06*o[3]-6.41;
    for(int i=0;i<14;i++)x+=l[i]*o[6+i];
    if(j==14)s[951]=x;
    double speed=clip1(x-s[951],5.);
    s[951]=x;
    int front=gains[5]==1;
    double risk=front?x+speed-6.:-x-1.5*speed-13.;
    if(!s[952] && j>=(front?15:21) && j<=40 && risk>0)s[952]=j+1;
    if(!s[952])return APPLIED;
    double scale=j+1-s[952]<gains[4]?bound((risk+3.)/10.,0.,1.):0.;
    for(int i=0;i<4;i++){
        double*v=s+953+i;
        *v+=clip1(gains[i]*scale-*v,.09);
        if(i==3)u[5]+=*v;else {u[2+i]+=*v;u[11+i]-=*v;}
    }
    s[984]++;
    const double*q=p+(int)p[(int)p[5]];
    if(bounded_motion(q,o,u))return lockout(s,18);
    inside(s,u,q[5]);
    return APPLIED;
}
