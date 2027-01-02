/* Target a quiet support after extension. Effects taper as projection returns. */
static int assist(const double*p,double*s,int t,const double*o,double*u){
    if(!gains[5])return APPLIED;
    int status=gains[5]<0?baseline(p,s,t,o,u):prior(p,s,t,o,u);
    int j=t-100;
    if(status||j<14||j>135||gains[5]<2)return status;
    const double l[14]={-7.18,0,39.35,-25.18,8.61,-28.07,11.77,0,0,7.18,0,-39.35,25.18,-8.61};
    double x=132.06*o[3]-6.41;
    for(int i=0;i<14;i++)x+=l[i]*o[6+i];
    if(j==14)s[941]=x;
    double speed=clip1(x-s[941],5.);
    s[941]=x;
    double look=x+speed*gains[2];
    double err=0.;
    if(j>=15 && look>gains[3])err=-gains[0]*bound((look-gains[3])/9.,0.,1.);
    if(j>=21 && look< -gains[4])err=gains[1]*bound((-look-gains[4])/9.,0.,1.);
    if(j>105)err=0.;
    if(err!=0.)s[942]=1.;
    if(!s[942])return APPLIED;
    const double d[4]={.22,-.16,-.12,.28};
    for(int i=0;i<4;i++){
        double*v=s+943+i;
        *v+=clip1(err*d[i]-*v,.075);
        if(i==3)u[5]+=*v;else {u[2+i]+=*v;u[11+i]-=*v;}
    }
    s[984]++;
    const double*q=p+(int)p[(int)p[5]];
    if(bounded_motion(q,o,u))return lockout(s,18);
    inside(s,u,q[5]);
    return APPLIED;
}
