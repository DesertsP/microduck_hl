/* Target shaping near the end of travel. This does not change simulator
   limits. Count excursions before redistributing a correction. */
static void shape_d(double*s,const double*o,double*u,const double*k,double risk){
    static const double lower[14]={-.43633,-.29667,-1.11290,-1.56590,-1.67473,-1.9199,-1.9199,-2.96706,-.34907,-.5236,-.47127,-2.0287,-1.5757,-.76873};
    static const double upper[14]={.5236,.47127,2.0287,1.5757,.76873,.6981,1.2217,2.96706,.34907,.43633,.29667,1.1129,1.5659,1.67473};
    double w=bound((risk-.08)/.22,0.,1.);
    double rate=k[50]*(1.-w)+w*k[51];
    double peak=0.;
    for(int j=0;j<14;j++){
        double span=fmin(upper[j]-u[j],u[j]-lower[j]);
        if(span<0.)peak=fmax(peak,-span);
        if(span>=k[49])continue;
        double gap=k[49]-span;
        double take=gap*gap/(gap+k[49]+.00001);
        double shift=(u[j]>.5*(lower[j]+upper[j])?-1.:1.)*rate*take;
        u[j]+=shift;
        s[3208+j]+=shift*k[52];
        s[3272]+=fabs(shift);
    }
    if(peak>1.e-7)s[3270]++;
    s[3271]=fmax(s[3271],peak);
}
static void course_d(const double*o,double*s,double*x,const double*k,double risk){
    double *z=s+3275;
    double e=clip1(o[50]-o[2],4.);
    double w=bound((risk-.06)/.18,0.,1.);
    if(fabs(o[50])>.06 || (fabs(o[48])<=.02 && fabs(o[49])<=.02)){
        z[0]=z[1]=0.;
    }else{
        z[0]=clip1(z[0]*.997+.02*e,.6);
        z[1]+=.12*(e-z[1]);
        double trim=k[53]*z[0]+k[54]*z[1];
        x[50]+=(1.-w)*clip1(trim,.55);
    }
    if(fabs(o[49])>.02 && fabs(o[50])<=.06)x[49]*=1.+k[55];
    if(o[48]<-.02)x[48]*=1.+k[56];
}
