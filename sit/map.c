/* Local linear feedback with a separate internal reference and physical command. */
static int assist(const double*p,double*s,int t,const double*o,double*u){
    int j=t-100;
    if(!gains[5]||j<0)return APPLIED;
    if(j==0)s[951]=o[3];
    if(s[951]>gains[0])return baseline(p,s,t,o,u);
    if(j>=100)return APPLIED;
    const double *q=p+(int)p[(int)p[5]];
    int k=0;
    while(k+1<STAGES&&j>=edge[k+1])k++;
    double z[48],raw[14];
    for(int i=0;i<48;i++)z[i]=(i<34||!j?o[i]:s[920+i-34])-input0[k][i];
    for(int i=0;i<14;i++){
        double v=0.;
        for(int l=0;l<48;l++)v+=z[l]*coeff[k][l][i];
        raw[i]=offset[k][i]+clip1(gains[1]*v,gains[2]);
        if(!valid_number(raw[i]))return lockout(s,18);
    }
    for(int i=0;i<14;i++){
        double a=i>=5&&i<=8?.5:.7;
        double last=j?s[934+i]:o[34+i];
        s[920+i]=raw[i];
        double v=s[934+i]=a*raw[i]+(1.-a)*last;
        double weight=gains[3]*bound((gains[4]+15.-j)/15.,0.,1.);
        u[i]+=weight*(v-u[i]);
    }
    s[984]++;
    if(bounded_motion(q,o,u))return lockout(s,18);
    inside(s,u,q[5]);
    return APPLIED;
}
