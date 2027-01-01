/* Counter forward overshoot late in the same get-up attempt. The parent
 * controls authorization, timeout, stable hold duration and fault status. */
static int landing_r(const double*p,double*s,const double*o,double*u,const double*k){
    if(s[0]!=RISE || s[1]<66. || s[1]>172.)return APPLIED;
    double v=o[3]+k[0]*o[1];
    double amplitude=bound((v-k[1])*k[2],0.,1.);
    if(o[5]>-.84)amplitude=0.;
    double *a=s+3550;
    a[0]+=clip1(amplitude-a[0],.25);
    if(a[0]<=0. && !a[1])return APPLIED;
    a[1]+=1.;
    for(int i=0;i<14;i++){
        double prior=o[34+i],delta=0.;
        if(i>=2&&i<=6)delta=k[i+1];
        if(i>=11)delta=-k[i-8];
        double target=u[i]+a[0]*delta;
        u[i]=prior+clip1(target-prior,p[164]);
    }
    inside(s,u,1.);
    return APPLIED;
}

