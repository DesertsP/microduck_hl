/* Approximate the teacher's mirrored recovery response in the extension window. */
static int assist(const double*p,double*s,int t,const double*o,double*u){
    int j=t-100;
    if(!gains[5] || j<18 || j>65)return APPLIED;
    double risk=-atan2(o[3],-o[5])-.04*clip1(o[1],1.);
    if(!s[985] && j>=gains[0] && j<=35 && risk>gains[1] && o[3]<-.014)s[985]=j+1;
    if(!s[985])return APPLIED;
    double age=j+1-s[985];
    double gate=age<gains[2]?bound((risk+.006)/.044,0.,1.):0.;
    double amp=gains[5]*gate;
    double delta[4]={.04*amp,gains[3]*amp,gains[4]*amp,.05*amp};
    for(int i=0;i<4;i++){
        double*v=s+970+i;
        *v+=clip1(delta[i]-*v,.045);
        if(i==3)u[6]+=*v;
        else {u[2+i]+=*v;u[11+i]-=*v;}
    }
    s[984]++;
    const double*q=p+(int)p[(int)p[5]];
    if(bounded_motion(q,o,u))return lockout(s,18);
    inside(s,u,q[5]);
    return APPLIED;
}
