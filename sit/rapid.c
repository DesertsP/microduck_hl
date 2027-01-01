/* Decide once. A transfer may finish before a new seated action begins. */
static int assist(const double *p,double *s,int t,const double *o,double *u){
    int j=t-100;
    if(j<0 || j>=100 || !gains[5])return APPLIED;
    double pitch=atan2(o[3],-o[5]),rate=clip1(o[1],2.);
    /* Wait for sustained backward lean after the extension transient. */
    if(j>=27 && pitch < -.029 && fabs(rate)<.12)s[987]+=1.;
    else s[987]=0.;
    if(!s[985] && j>=21 && j<=41 && pitch<-.055 && rate<-.13 && pitch+.08*rate < -gains[3]){
        s[985]=j+1;
        s[988]=1.;
    }
    if(!s[985] && ((j<=50 && s[987]>=6) || (j>=53 && j<=74 && pitch<-.037 && pitch+.075*rate<-.045 && rate<-.035)))
        s[985]=j+1;
    if(!s[985])return APPLIED;
    double age=j+1-s[985];
    double cmd=(s[985]>53 ? age<16 && pitch<.05 && rate<1.1 : age<(s[988]?gains[5]:16) && pitch+.065*rate<.045)?1.:0.;
    if(!cmd)s[986]=1.;
    if(s[986])cmd=0.;
    for(int i=0;i<4;i++){
        double *v=s+980+i;
        const double late[4]={.29,-.25,-.22,.28};
        const double normal[4]={.2,-.1,-.08,.12};
        *v+=clip1(cmd*(s[985]>53?late[i]:s[988]?gains[i==3?4:i]:normal[i])-*v,.048);
        if(i==3)u[5]+=*v;
        else {u[2+i]+=*v;u[11+i]-=*v;}
    }
    s[984]+=1.;
    const double*q=p+(int)p[(int)p[5]];
    if(bounded_motion(q,o,u))return lockout(s,18);
    inside(s,u,q[5]);
    return APPLIED;
}
