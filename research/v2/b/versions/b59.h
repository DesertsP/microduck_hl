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
    /* A short residual per unit joint speed, with acceleration
     * aligned to the last public error, is evidence of motion already
     * following the request. Avoid adding an anticipatory swing. */
    double av=0.,ve=0.,ee=0.,ae=0.;
    for(int j=0;j<10;j++){
        int i=j<5?j:j+4;
        double q=o[20+i],e=o[34+i]-o[6+i],dv=q-a[1+j];a[1+j]=q;
        av+=dv*dv;ve+=q*q;ee+=e*e;ae+=e*dv;
    }
    a[26]+=.05*(av-a[26]);
    a[27]+=.05*(ve-a[27]);
    a[28]+=.05*(ee-a[28]);
    a[29]+=.05*(ae-a[29]);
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

static int acceptable_b(const double*o,double risk,const double*k,const double*a){

    /* Stay inside a calibrated contact-response envelope. Unusually
     * high vibration scores may correspond to a compression transient
     * or bias, rather than a uniform yielding surface. Require agreement
     * with the slow pitch estimate and remaining foot reach. */
    FootB l=foot_b(o,0),r=foot_b(o,1);
    double extension=.036*(l.reach+r.reach-12.);
    double predicted=o[3]+clip1(.04*(o[2]*o[4]-o[1]*o[5]),.06);
    if(a[107]>.150*.150)return 0;
    double ratio=(a[28]+.01)/(a[27]+.5);
    double aligned=a[29]/sqrt((a[26]+1.)*(a[28]+.01));
    if(ratio<.114*.114 && aligned>.52)return 0;
    /* The yaw channel on the nominal support law lags when the foot
     * reaches forward. Avoid extending that phase in a surge. */
    if(extension>.78 && risk<.37)return 0;
    if(extension>.60 && (o[1]<-.5 || o[1]>.18))return 0;
    if(fabs(o[4])>.070 && a[107]>.130*.130)return 0;
    if(o[48]>.24 && o[3]>-.046 && predicted>-.050)return 0;
    return a[80]<-k[2] && extension<k[1] && a[105]<k[4];

}
static int fire_b(const double*o,double risk,const double*k,const double*a){
    if(a[105]<(a[106]>.5?.69:.71))return 0;
    if(o[3]*o[3]+o[4]*o[4]>.124*.124)return 0;
    if(o[48]>.05){
        if(a[80]>-.12 || o[3]>-.032 || fabs(o[4])>.107 || risk<=.32)return 0;
        return acceptable_b(o,risk,k,a)?1:-1;
    }

    if(a[106]<=.5)return 0;
    if(o[3]<=.038 || risk<=.44)return 0;
    /* Do not initiate a new transfer when the feet may already be planted. */
    double u2=0.;
    for(int j=0;j<14;j++)if(j<5 || j>=9)u2+=o[20+j]*o[20+j];
    FootB left=foot_b(o,0),right=foot_b(o,1);
    if(u2<4. || fabs(left.down-right.down)<3.6)return -2;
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



