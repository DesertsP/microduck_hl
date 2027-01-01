/* Decide once. A transfer may finish before a new seated action begins. */
static int assist(const double *p,double *s,int t,const double *o,double *u){
    int j=t-100;
    if(j<0 || j>=100 || !gains[5])return APPLIED;
    double pitch=atan2(o[3],-o[5]),rate=clip1(o[1],2.);
    double lead=pitch+.075*rate;
    if(!s[985] && j<=74 && ((j>=36 && j<46 && lead<-gains[3] && pitch<-.016 && rate<-.08) ||
        (j>=53 && lead<-.045 && pitch<-.037 && rate<-.035)))
        s[985]=j+1;
    if(!s[985])return APPLIED;
    double age=j+1-s[985];
    double cmd=age<(s[985]>53?16:gains[5]) && pitch<.05 && rate<1.1?1.:0.;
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
