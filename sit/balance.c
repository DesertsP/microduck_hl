/* Offline seat-only postprocessor. No simulator parameters, loads or event labels. */
static int assist(const double *p,double *s,int t,const double *o,double *u){
    int j=t-100;
    if(j<0 || j>=100 || (gains[0]==0. && gains[1]==0. && gains[2]==0.))return APPLIED;
    double pitch=atan2(o[3],-o[5]);
    double rate=clip1(o[1],2.);
    double pred=pitch+gains[4]*rate;
    double risk=bound((-gains[3]-pred)*20.,0.,1.);
    double window=bound((j-gains[5]+1.)/6.,0.,1.)*bound((94.-j)/12.,0.,1.);
    double cmd=window*risk;
    if(j>=94)cmd=0.;
    if(cmd<=0. && !s[984])return APPLIED;
    /* Extension bias, symmetric in the mirrored motor coordinates. */
    for(int i=0;i<3;i++){
        double *v=s+980+i;
        *v+=clip1(cmd*gains[i]-*v,.025);
        u[2+i]+=*v;
        u[11+i]-=*v;
    }
    if(!s[984])s[985]=j+1;
    s[984]+=1.;
    const double*q=p+(int)p[(int)p[5]];
    if(bounded_motion(q,o,u))return lockout(s,18);
    inside(s,u,q[5]);
    return APPLIED;
}
