/* [preload, posterior gain, entry, risk, lead, enabled] */
static int assist(const double*p,double*s,int t,const double*o,double*u){
    if(!gains[5])return APPLIED;
    int status=baseline(p,s,t,o,u),j=t-100;
    if(j==0)s[951]=o[3];
    if(status||j<3||j>155)return status;
    double pitch=atan2(o[3],-o[5]),rate=clip1(o[1],2.);
    int changed=0;
    if(gains[0] && j<=20 && s[951]>=gains[2]){
        double scale=j<13?bound((s[951]-gains[2]+.005)*32.,0.,1.)*gains[0]:0.;
        const double d[3]={.10,-.10,-.08};
        for(int i=0;i<3;i++){
            double*v=s+953+i;
            *v+=clip1(scale*d[i]-*v,.07);
            u[2+i]+=*v;u[11+i]-=*v;
        }
        changed=1;
    }
    if(j>=19 && gains[1]){
        double risk=-pitch-gains[4]*clip1(rate,1.8)-gains[3];
        double err=j>=114?0.:bound(risk*12.,0.,1.)*gains[1];
        if(err>0)s[952]=1.;
        if(s[952]){
            const double d[4]={.16,-.12,-.10,.28};
            for(int i=0;i<4;i++){
                double*v=s+979-i;
                *v+=clip1(err*d[i]-*v,.07);
                if(i==3)u[5]+=*v;else {u[2+i]+=*v;u[11+i]-=*v;}
            }
            changed=1;
        }
    }
    if(!changed)return APPLIED;
    s[984]++;
    const double*q=p+(int)p[(int)p[5]];
    if(bounded_motion(q,o,u))return lockout(s,18);
    inside(s,u,q[5]);
    return APPLIED;
}
