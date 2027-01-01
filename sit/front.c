/* Use measured seated lean to limit forward momentum during extension. */
static int assist(const double*p,double*s,int t,const double*o,double*u){
    if(!gains[5])return APPLIED;
    int status=baseline(p,s,t,o,u),j=t-100;
    if(j==0)s[951]=o[3];
    if(status||j<gains[4]||j>58||gains[5]<0||s[951]<.085)return status;
    double pitch=atan2(o[3],-o[5]),rate=clip1(o[1],2.);
    if(j>=gains[4]+gains[5] || (j>14 && pitch+.045*rate<-.035))s[952]=1.;
    double scale=s[952]?0.:bound((s[951]-.08)*32.,0.,1.);
    for(int i=0;i<4;i++){
        double*v=s+953+i;
        *v+=clip1(scale*gains[i]-*v,.07);
        if(i==3)u[5]+=*v;else {u[2+i]+=*v;u[11+i]-=*v;}
    }
    s[984]++;
    const double*q=p+(int)p[(int)p[5]];
    if(bounded_motion(q,o,u))return lockout(s,18);
    inside(s,u,q[5]);
    return APPLIED;
}
