/* t is the q09 skill clock. Unfiltered references remain private controller state. */
static int assist(const double*p,double*s,int t,const double*o,double*u){
    if(!gains[5]||t<0||t>=200)return APPLIED;
    const double*q=p+(int)p[(int)p[5]];
    int j=t-100;
    if(j<0 && !gains[0])return APPLIED;
    int k=0;
    while(k+1<NPHASE && j>=edge[k+1])k++;
    double z[48],raw[14];
    for(int i=0;i<48;i++){
        double a=i<34?o[i]:(s[984]?s[920+i-34]:o[i]);
        z[i]=a-xbar[k][i];
    }
    for(int i=0;i<14;i++){
        double d=0.;
        for(int l=0;l<48;l++)d+=z[l]*K[k][l][i];
        double r=mean[k][i]+clip1(d*(j<0?gains[1]:gains[2]),gains[3]);
        if(!valid_number(r))return lockout(s,18);
        raw[i]=r;
    }
    for(int i=0;i<14;i++){
        double a=i>=5&&i<=8?.5:.7;
        double last=s[984]?s[934+i]:o[34+i];
        s[920+i]=raw[i];
        double v=s[934+i]=a*raw[i]+(1.-a)*last;
        double blend=j<0?1.:bound((gains[4]+20.-j)/20.,0.,1.);
        u[i]+=blend*(v-u[i]);
    }
    s[984]++;
    if(bounded_motion(q,o,u))return lockout(s,18);
    inside(s,u,q[5]);
    return APPLIED;
}
