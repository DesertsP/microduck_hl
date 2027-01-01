/* Project the teacher response onto symmetric joints and regulate recovery. */
static int assist(const double*p,double*s,int t,const double*o,double*u){
    int j=t-100;
    if(!gains[5]||j<23||j>80)return APPLIED;
    double pitch=atan2(o[3],-o[5]),rate=clip1(o[1],2.);
    s[977]=pitch<-.020?s[977]+1:0;
    if(!s[985] && j>=29 && j<=35 && s[977]>=4)s[985]=j+1;
    if(!s[985])return APPLIED;
    int age=j+1-(int)s[985];
    if(pitch+.07*rate>.035 || age>=gains[4])s[986]=1.;
    for(int i=0;i<4;i++){
        double*v=s+970+i;
        *v+=clip1((s[986]?0.:gains[i])-*v,gains[5]);
        if(i==3)u[5]+=*v;
        else {u[2+i]+=*v;u[11+i]-=*v;}
    }
    s[984]++;
    const double*q=p+(int)p[(int)p[5]];
    if(bounded_motion(q,o,u))return lockout(s,18);
    inside(s,u,q[5]);
    return APPLIED;
}
