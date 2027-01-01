/* Offline-fitted affine gain schedule. No simulation or inference calls.
   Params: raw blend, ridge gain scale, down/up mix, coast, max delta, fade. */
static int student(const double*p,double*s,const double*o,double*u,int flags,int slot){
    int t=s[900]?(int)s[901]:-50;
    int rc=duck_action(p,s,o,u,flags,slot);
    if(rc || slot!=SITSTAND || t<0 || t>=300 || !s[900])return rc;
    const double *q=p+(int)p[(int)p[5]];
    const double *row=weights+62*14*t;
    double x[48];
    for(int j=0;j<48;j++){
        double z=o[j];
        if(t>0 && j>=34)z+=params[0]*(s[1600+j-34]-z);
        x[j]=(z-row[j])*params[1];
    }
    double mix=t<100?params[2]:t<140?params[3]:t<164?params[4]:params[4]*bound((params[6]-t)/24.,0.,1.);
    for(int i=0;i<14;i++){
        double predicted=row[48+i];
        for(int j=0;j<48;j++)predicted+=x[j]*row[62+j*14+i];
        double raw=row[48+i]+clip1(predicted-row[48+i],params[5]);
        s[1600+i]=raw;
        double a=(i>=5&&i<=8)?.5:.7;
        double desired=o[34+i]+a*(raw-o[34+i]);
        u[i]+=mix*(desired-u[i]);
    }
    if(bounded_motion(q,o,u))return lockout(s,18);
    inside(s,u,q[5]);
    return APPLIED;
}
