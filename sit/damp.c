/* V2 acts first. Regulate excess pitch and absorb velocity after extension. */
static int assist(const double*p,double*s,int t,const double*o,double*u){
    if(!gains[5])return APPLIED;
    int status=baseline(p,s,t,o,u),j=t-100;
    if(status||j<19||j>155||gains[5]<0)return status;
    double pitch=atan2(o[3],-o[5]),speed=clip1(o[1],1.8);
    double pred=pitch+gains[4]*speed;
    double risk=gains[5]==1?pred-.065:-pred-.034;
    double err=bound(risk*12.,0.,1.)*(gains[5]==1?-1.:1.);
    if(j>=114)err=0.;
    if(err!=0.)s[952]=1.;
    if(!s[952])return APPLIED;
    for(int i=0;i<4;i++){
        double*v=s+953+i;
        *v+=clip1(err*gains[i]-*v,.07);
        if(i==3)u[5]+=*v;else {u[2+i]+=*v;u[11+i]-=*v;}
    }
    s[984]++;
    const double*q=p+(int)p[(int)p[5]];
    if(bounded_motion(q,o,u))return lockout(s,18);
    inside(s,u,q[5]);
    return APPLIED;
}
