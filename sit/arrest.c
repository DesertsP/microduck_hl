/* One triggered recovery at a time. Projection in mm. */
static int assist(const double*p,double*s,int t,const double*o,double*u){
    if(!gains[5])return APPLIED;
    int status=v4(p,s,t,o,u),j=t-100;
    if(status||j<14||j>=195||gains[5]<0)return status;
    const double l[14]={-7.18,0,39.35,-25.18,8.61,-28.07,11.77,0,0,7.18,0,-39.35,25.18,-8.61};
    double x=132.06*o[3]-6.41;
    for(int i=0;i<14;i++)x+=l[i]*o[6+i];
    if(!s[930] && j>=18 && j<=38 && x>9.)s[930]=j+1;
    if(!s[930])return APPLIED;
    int age=j+1-(int)s[930];
    if(age>=gains[4]||x<2.)s[931]=1.;
    for(int i=0;i<4;i++){
        double*v=s+932+i;
        *v+=clip1((s[931]?0.:gains[i])-*v,.10);
        if(i==3)u[5]+=*v;else {u[2+i]+=*v;u[11+i]-=*v;}
    }
    s[984]++;
    const double*q=p+(int)p[(int)p[5]];
    if(bounded_motion(q,o,u))return lockout(s,18);
    inside(s,u,q[5]);
    return APPLIED;
}
