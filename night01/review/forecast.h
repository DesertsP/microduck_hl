/* Trial a short prediction through a shadow copy. Real guard and state
   always consume unmodified measurements. No privileged delay input. */
API int forecast_step(const double*p,double*s,const double*o,double*u,int flags,int mode) {
    if(mode<19||mode>30)return lockout(s,22);
    double *z=s+3300;
    int go=fabs(o[48])>.02||fabs(o[49])>.02||fabs(o[50])>.06;
    int probe=!go && z[0]>0. && z[1]<115. && s[0]==NORMAL;
    double b[4096],v[61],a[14];
    if(probe)memcpy(b,s,4096*sizeof(double));
    int status=duck_step(p,s,o,u,flags);
    if(status||s[0]!=NORMAL)return status;
    if(go){z[0]=1.;z[1]=0.;z[2]=0.;z[3]=0.;return APPLIED;}
    if(!probe)return APPLIED;
    double t=++z[1];
    double pitch=o[3]+.048*o[1],roll=o[4]-.048*o[0];
    double danger=bound((sqrt(pitch*pitch+roll*roll)-.027)*26.,0.,1.);
    double spin=bound((fabs(o[1])-.16)*2.,0.,1.);
    double phase=bound(fabs(o[9]+o[18]+.01*(o[23]+o[32]))*3.,0.,1.);
    double motion=bound(fabs(o[23]+o[32])*.12,0.,1.);
    double level=bound(danger+.45*spin+.25*motion,0.,1.);
    if(t<=1.)z[3]=phase;
    z[2]=.82*z[2]+.18*level;
    double k=mode%3;
    double tau=k==0?.006:(k==1?.012:.018);
    double weight=1.;
    if(mode>=22&&mode<=24)weight=.15+.85*bound(level+z[2],0.,1.);
    if(mode>=25&&mode<=27)weight=bound((17.-t)/5.,0.,1.)*(.60+.40*z[3]);
    if(mode>=28)weight=.6+.4*level;
    weight*=bound((115.-t)/20.,0.,1.);
    if(weight<=.0001)return APPLIED;
    forecast(o,tau,mode>=28?.003:0.,v);
    if(duck_step(p,b,v,a,flags)!=APPLIED||b[0]!=NORMAL)return APPLIED;
    z[4]+=1.;
    for(int j=0;j<14;j++){
        double diff=a[j]-u[j];
        if(diff>.095)diff=.095;
        if(diff<-.095)diff=-.095;
        u[j]+=weight*diff;
        double base=o[34+j];
        if(u[j]>base+.39)u[j]=base+.39;
        if(u[j]<base-.39)u[j]=base-.39;
        if(!valid_number(u[j]))return lockout(s,11);
    }
    inside(s,u,1.);
    return APPLIED;
}
