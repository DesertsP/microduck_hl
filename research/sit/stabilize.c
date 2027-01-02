/* Use projected excess only after the forward weight transfer. */
static int assist(const double*p,double*s,int t,const double*o,double*u){
    if(!gains[5])return APPLIED;
    int j=t-100;
    int rc=v4(p,s,t,o,u);
    if(rc||j<15||j>191||gains[5]<0)return rc;
    const double l[14]={-7.18,0,39.35,-25.18,8.61,-28.07,11.77,0,0,7.18,0,-39.35,25.18,-8.61};
    double x=132.06*o[3]-6.41;
    for(int i=0;i<14;i++)x+=l[i]*o[6+i];
    if(j==15)s[930]=x;
    double speed=clip1(x-s[930],4.);
    s[930]=x;
    double risk=x+speed*gains[4]-gains[5];
    if(risk>0. && j<150)s[931]=1.;
    if(!s[931])return APPLIED;
    double amp=j>165?0.:bound(risk/9.,0.,1.);
    for(int i=0;i<4;i++){
        double*v=s+932+i;
        *v+=clip1(amp*gains[i]-*v,.10);
        if(i==3)u[5]+=*v;else {u[2+i]+=*v;u[11+i]-=*v;}
    }
    s[984]++;
    const double*q=p+(int)p[(int)p[5]];
    if(bounded_motion(q,o,u))return lockout(s,18);
    inside(s,u,q[5]);
    return APPLIED;
}
