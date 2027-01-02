/* B15. Smooth quadratic forecast from observable body and leg histories.
 * Gating is causal and before motion authority. Body attitude and residuals
 * are not altered on the path to q09. */
static double inertia_b(const double *x,int idle){
    const double *m=sb_model[idle];
    double a[73],s=0.;
    for(int i=0;i<72;i++)a[i]=(x[i]-m[i])*m[72+i];
    a[72]=1.;
    m+=144;
    for(unsigned i=0;i<sizeof(sb_idx)/sizeof(*sb_idx);i++){
        double v=0.;
        for(int j=0;j<73;j++)v+=a[j]*(*m++);
        s+=v*a[sb_idx[i]];
    }
    return s;
}
static double assess_b(const double *o,double *a){
    double x[72];feature_b(o,a,x);
    int forward=o[48]>.05;
    int idle=fabs(o[48])<=.02&&fabs(o[49])<=.02&&fabs(o[50])<=.06;
    a[33]=forward?a[33]+1.:(idle?a[33]:0.);
    a[34]=forward?0.:a[34]+1.;
    a[35]=a[33]>=8. && a[34]<=90.;
    double angle=o[3]*o[3]+o[4]*o[4];
    a[39]=angle>.027?18.:a[39]-1.;
    if(!a[35] || a[39]>0. || fabs(o[3])<.020 || angle>.025 || fabs(o[1])>1.9)return -99.;
    if(forward){
        if(x[24]>-.12 || x[48]>-.065 || fabs(o[50])>.38)return -99.;
    }else{
        if(a[34]<3. || x[24]<.21 || x[48]<.07 || o[1]>.94 || o[1]<-.9)return -99.;
    }
    return inertia_b(x,!forward);
}
API void inspect_b(const double*o,int len,int n,double*out){
    for(int i=0;i<n;i++){
        double a[296]={0.};
        for(int t=0;t<len;t++)out[i*len+t]=assess_b(o+(i*len+t)*51,a);
    }
}
static int fire_b(const double*o,double risk,const double*k){
    if(o[3]*o[3]+o[4]*o[4]>k[11]*k[11])return 0;
    if(o[48]>.05)return o[3]<-k[2] && risk>k[0];
    return o[3]>k[4] && risk>k[10];
}
static int wake_b(const double *o,double *a){
    return fire_b(o,assess_b(o,a),kb);
}
API void grid_b(const double*o,int len,const double*k,int n,int*when){
    double a[296]={0.};
    for(int j=0;j<n;j++)when[j]=-1;
    for(int t=0;t<len;t++){
        double risk=assess_b(o+51*t,a);
        if(risk==-99.)continue;
        for(int j=0;j<n;j++){
            if(when[j]<0 && fire_b(o+51*t,risk,k+12*j))when[j]=t;
        }
    }
}

