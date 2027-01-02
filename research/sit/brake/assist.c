/* Sagittal transfer following the teacher's delayed extension. */
static int assist(const double*p,double*s,int t,const double*o,double*u){
    int j=t-100;
    if(!gains[5]||j<12||j>49)return APPLIED;
    double pitch=atan2(o[3],-o[5]),rate=clip1(o[1],2.);
    double knee=.5*(o[9]-o[18]);
    int conditioned=gains[0]<0;
    int slow=(j<=17?knee>.54:j<=19?knee>.30:knee>.16);
    if(!s[985] && (!conditioned||slow) && j>=fabs(gains[0]) && j<=22 && pitch+.04*rate<-gains[1])s[985]=j+1;
    if(!s[985])return APPLIED;
    int age=j+1-(int)s[985];
    /* A short second transfer is allowed only if recovery has stalled. */
    if(gains[5]>20 && !s[986] && age>=9 && age<=15 && pitch<-.032 && rate<.12)s[975]=1.;
    if(pitch+.065*rate>.048 || age>=(gains[5]>20?(s[975]?20:10):gains[5]))s[986]=1.;
    for(int i=0;i<3;i++){
        double*v=s+970+i;
        *v+=clip1((s[986]?0.:gains[i+2])-*v,.065);
        u[2+i]+=*v;u[11+i]-=*v;
    }
    s[984]++;
    const double*q=p+(int)p[(int)p[5]];
    if(bounded_motion(q,o,u))return lockout(s,18);
    inside(s,u,q[5]);
    return APPLIED;
}
