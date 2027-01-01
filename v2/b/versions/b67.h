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
    double v[VN],z=vibration_gain_b[0];
    vibration_b(a,o,v);
    for(int j=0;j<VN;j++)z+=vibration_gain_b[j+1]*v[j];
    a[104]=bound(z,0.,1.25);
    if(forward)a[105]+=.08*(a[104]-a[105]);
    else if(!idle || a[34]>90.)a[105]=0.;
    if(forward)a[106]=fabs(o[50])>.7?1.:a[106]*.8;
    else if(!idle || a[34]>90.)a[106]=0.;
    a[33]=forward?a[33]+1.:(idle?a[33]:0.);
    a[34]=forward?0.:a[34]+1.;
    a[35]=a[33]>=8. && a[34]<=90.;
    double angle=o[3]*o[3]+o[4]*o[4];
    a[39]=angle>.027?18.:a[39]-1.;
    /* Do not initiate a new rescue during a rebound from a major excursion.
     * Keep the recent peak as a decaying shoulder on the arming envelope. */
    a[107]=a[35]?fmax(angle,a[107]*.996):0.;
    /* Late braking after forward motion. Predict gravity in 60 ms;
     * respect angular excursions and yaw energy on either support side. */
    if(!a[35] || !idle || a[39]>0. || o[3]>=-.045 || angle>.021 || fabs(o[1])>1.9)return -99.;
    double pred=o[3]+clip1(.060*(o[2]*o[4]-o[1]*o[5]),.090);
    return -pred;
}
API void inspect_b(const double*o,int len,int n,double*out){
    for(int i=0;i<n;i++){
        double a[296]={0.};
        for(int t=0;t<len;t++)out[i*len+t]=assess_b(o+(i*len+t)*51,a);
    }
}

static int fire_b(const double*o,double risk,const double*k,const double*a){
    if(a[34]<k[0] || a[105]<k[4] || a[105]>1.12)return 0;
    if(fabs(o[2])>k[1] || o[3]>-k[2] || risk<=k[10])return 0;
    if(fabs(o[4])>k[11] || a[50]>-.34 || a[51]>-.17)return 0;
    /* A late long reach or toe retraction can already be a sliding step.
     * Do not initiate active re-placement if rotation or extension has
     * left the early intervention envelope. A veto latches for this stop. */
    FootB l=foot_b(o,0),r=foot_b(o,1);
    double extension=.036*(l.reach+r.reach-12.);
    double omega2=o[0]*o[0]+o[1]*o[1]+o[2]*o[2];
    if(extension>k[6] || omega2>k[3]*k[3] || a[107]>.152*.152)return -2;
    return 2;
}
static int wake_b(const double*o,double*a){
    double risk=assess_b(o,a);
    if(!a[35])a[109]=0.;
    if(risk==-99.)return 0;
    int event=fire_b(o,risk,kb,a);
    if(event==0)return 0;
    if(a[109]==0. || (a[109]==-1. && (event<0?-event:event)==2))a[109]=event;
    return a[109]==(event<0?-event:event);
}
API void grid_b(const double*o,int len,const double*k,int n,int*when){
    double a[296]={0.};
    for(int j=0;j<n;j++)when[j]=-1;
    for(int t=0;t<len;t++){
        double risk=assess_b(o+51*t,a);
        if(!a[35])for(int j=0;j<n;j++)if(when[j]<0)when[j]=-1;
        if(risk==-99.)continue;
        for(int j=0;j<n;j++)if(when[j]<0){
            int event=fire_b(o+51*t,risk,k+12*j,a);
            if(event==0)continue;
            if(when[j]==-1 || (when[j]==-2 && (event<0?-event:event)==2))
               when[j]=(event>0)?t:event-1;
        }
    }
    for(int j=0;j<n;j++)if(when[j]<0)when[j]=-1;
}



