/* R02 development-only addendum, compiled instead of changing R01. */
static double blend;
API void set_blend(double b){blend=b;}
API int replay(const double*p,double*s,const double*obs,double*u){
    int j=(int)s[901]-100;
    int ret=r01_replay(p,s,obs,u);
    if(ret||s[990]||blend<=0.||j<20||j>=84||(int)obs[51]!=1)return ret;
    const double *q=p+(int)p[(int)p[5]];
    double target[14],*memory=s+1500;
    if(memory[4]<1.)memory[4]=40.;
    hold(q+32,memory,obs,target);
    double ahead=atan2(obs[3],-obs[5])+.06*clip1(obs[1],1.5);
    double risk=bound((ahead-.065)/.06,0.,1.);
    double goal=risk*blend*bound((j-19.)/6.,0.,1.)*bound((77.-j)/9.,0.,1.);
    s[1550]+=clip1(goal-s[1550],.09);
    if(s[1550]<=0.)return ret;
    for(int i=0;i<14;i++)u[i]+=clip1(s[1550]*(target[i]-u[i]),.08);
    if(bounded_motion(q,obs,u))return lockout(s,18);
    inside(s,u,q[5]);
    return ret;
}
