/* A single pulse, no second attempt, under the original skill guard. */
static int recover(const double*p,double*s,int t,const double*o,double*u){
    int j=t-100;
    if(j<11 || j>=85)return APPLIED;
    if(!s[1001]){
        if(!predict_tip(s,j,o))return APPLIED;
        s[1001]=1.;
    }
    double weight=s[1007]++<rr_width?1.:0.;
    for(int i=0;i<3;i++){
        double *v=s+1002+i;
        *v+=clip1(weight*rr_joint[i]-*v,.05);
        u[2+i]+=*v;u[11+i]-=*v;
    }
    s[984]+=1.;
    const double*q=p+(int)p[(int)p[5]];
    if(bounded_motion(q,o,u))return lockout(s,18);
    inside(s,u,q[5]);
    return APPLIED;
}

