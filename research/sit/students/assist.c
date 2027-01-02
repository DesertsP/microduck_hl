/* Decide once. A transfer may finish before a new seated action begins. */
static int prior_assist(const double *p,double *s,int t,const double *o,double *u){
    int j=t-100;
    if(j<0 || j>=100 || !gains[5])return APPLIED;
    double pitch=atan2(o[3],-o[5]),rate=clip1(o[1],2.);
    /* Wait for sustained backward lean after the extension transient. */
    if(j>=27 && pitch < -gains[3] && fabs(rate)<.12)s[987]+=1.;
    else s[987]=0.;
    if(!s[985] && ((j<=50 && s[987]>=6) || (j>=53 && j<=74 && pitch<-.037 && pitch+.075*rate<-.045 && rate<-.035)))
        s[985]=j+1;
    if(!s[985])return APPLIED;
    double age=j+1-s[985];
    double cmd=(s[985]>53 ? age<16 && pitch<.05 && rate<1.1 : age<gains[5] && pitch+.065*rate<.045)?1.:0.;
    if(!cmd)s[986]=1.;
    if(s[986])cmd=0.;
    for(int i=0;i<4;i++){
        double *v=s+980+i;
        const double late[4]={.29,-.25,-.22,.28};
        *v+=clip1(cmd*(s[985]>53?late[i]:gains[i==3?4:i])-*v,.048);
        if(i==3)u[5]+=*v;
        else {u[2+i]+=*v;u[11+i]-=*v;}
    }
    s[984]+=1.;
    const double*q=p+(int)p[(int)p[5]];
    if(bounded_motion(q,o,u))return lockout(s,18);
    inside(s,u,q[5]);
    return APPLIED;
}

static int assist(const double*p,double*s,int t,const double*o,double*u){
    int rc=prior_assist(p,s,t,o,u),j=t-100;
    if(rc || gains[3]<1. || j<14 || j>64)return rc;
    static const double w[3][3][4]={{{0.00551, 0.00657, 0.01355, -0.00322}, {-0.33998, -0.08689, 0.18359, 0.29247}, {0.00051, -0.00274, 0.01073, -0.0008}}, {{0.02159, 0.01256, 0.01556, -0.00059}, {-0.37287, -0.21151, -0.24063, -0.20091}, {-0.02769, -0.00947, -0.01926, -0.0168}}, {{0.00691, 0.0147, 0.01527, -0.00314}, {-0.10945, -0.34047, -0.36885, -0.18598}, {-0.03866, -0.02555, -0.01966, -0.02719}}};
    int phase=j<25?0:j<40?1:2;
    double pitch=atan2(o[3],-o[5]),rate=clip1(o[1],1.5);
    double gate=bound((-.015-pitch-.06*rate)/.045,0.,1.);
    if(j>=55)gate=0.;
    for(int i=0;i<4;i++){
        double y=w[phase][0][i]+pitch*w[phase][1][i]+rate*w[phase][2][i];
        double *v=s+1030+i;
        *v+=clip1(gate*clip1(y*(gains[3]-1.),.085)-*v,.015);
        if(i==3)u[5]+=*v;
        else {u[2+i]+=*v;u[11+i]-=*v;}
    }
    if(gate>0)s[984]+=1.;
    if(!s[984])return APPLIED;
    const double*q=p+(int)p[(int)p[5]];
    if(bounded_motion(q,o,u))return lockout(s,18);
    inside(s,u,q[5]);
    return APPLIED;
}
