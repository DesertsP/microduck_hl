static int landing_r(const double*p,double*s,const double*o,double*u,const double*k){
    if(s[0]!=RISE || s[1]<k[3])return APPLIED;
    double v=o[3]+k[0]*o[1];
    double *a=s+3550;
    if(a[1]==0. && v>k[1] && o[5]<-.91 && o[3]>k[7] && o[1]>.0)a[0]=k[4];
    if(a[0]<=0.)return APPLIED;
    a[1]+=1.;
    double target[14];
    emergency(o,target);
    double strength=bound(a[0]/10.,0.,1.)*k[2];
    for(int i=0;i<14;i++){
        double prior=o[34+i];
        double z=target[i]+k[5]*(target[i]-o[34+i]);
        if(i>=5&&i<=8)z=u[i]+k[6]*(z-u[i]);
        double goal=u[i]+strength*(z-u[i]);
        u[i]=prior+clip1(goal-prior,p[164]);
    }
    a[0]--;
    if(allocate(u))return lockout(s,35);
    inside(s,u,1.);
    return APPLIED;
}
