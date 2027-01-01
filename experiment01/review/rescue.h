/* Append to the UNCHANGED night01_main/controller.c after defining
   static const double feedback[4368]. 61 causal inputs, no privileged state.
   The original dispatch stays available and is never patched. */
API int assist(const double*p,double*s,const double*o,double*u,int flags,int mode) {
    int status=duck_step(p,s,o,u,flags);
    if(status || s[0]!=NORMAL || !mode)return status;
    if(mode<0 || mode>18)return lockout(s,22);
    double *z=s+3300;
    int go=fabs(o[48])>.02||fabs(o[49])>.02||fabs(o[50])>.06;
    int k,bin=-1;
    double w=0., prior=z[0];
    double pitch=o[3]+.055*o[1];
    double roll=o[4]-.055*o[0];
    double risk=bound((sqrt(pitch*pitch+roll*roll)-.044)*19.,0.,1.);
    double rate=bound((fabs(o[1])-.35)*1.3,0.,1.);
    double swing=fabs(o[9]+o[18]+.012*(o[23]+o[32]));
    double phase=bound(swing*3.+fabs(o[23]+o[32])*.045,0.,1.);
    int hk=mode==1||mode==2||mode==6||mode==9||mode==12||mode==13||mode==17;
    if(go){
        if(z[1]>0.)z[0]=0.;
        z[0]+=1.;z[1]=0.;z[2]=0.;
        if(z[0]>=21.&&z[0]<=72.&&(mode>=9)){
            bin=z[0]<38.?0:(z[0]<56.?1:2);
            double gate=bound((fabs(pitch)-.055)*22.,0.,1.);
            if(mode==9||mode==10)w=.38*gate;
            if(mode==11||mode==12)w=.65*gate;
            if(mode==13||mode==14)w=.18*phase+.32*gate;
            if(mode>=15)w=.43*gate;
        }
    }else if(prior>0.){
        z[1]+=1.;
        int t=(int)z[1];
        if(t>115)return APPLIED;
        bin=t<=6?3:(t<=21?4:5);
        if(t==1)z[3]=phase;
        z[2]=.74*z[2]+.26*risk;
        double short_gain=bound((8.-t)*.5,0.,1.);
        double mid=bound((16.-t)*.25,0.,1.);
        double active=bound((rate+.65*risk+.55*z[2]),0.,1.);
        if(mode<=4) w=short_gain*(mode%2?.35:.72);
        else if(mode==5||mode==6)w=.38*mid*(.5+.5*z[3]);
        else if(mode==7||mode==8)w=.45*active*(mode==7?mid:1.);
        else if(mode<=14)return APPLIED;
        else w=.24*mid*(.45+.55*z[3])+.29*active;
        if(t>88)w*=(115.-t)/27.;
        if(t>40 && risk<.06 && rate<.06 && z[2]<.08)w=0.;
    }
    if(w<=.0001||bin<0)return APPLIED;
    z[4]+=1.;
    const double*a=feedback+bin*728;
    for(k=0;k<14;k++){
        int joint=k==2||k==3||k==11||k==12;
        if(hk&&!joint)continue;
        if(mode==16&&(k>=5&&k<=8))continue;
        if(mode==18&&k!=4&&k!=13)continue;
        double target=a[k];
        for(int j=0;j<51;j++)target+=o[j]*a[14*(j+1)+k];
        double delta=target-u[k];
        if(delta>.21)delta=.21;
        if(delta<-.21)delta=-.21;
        u[k]+=w*delta;
        double prev=o[34+k];
        if(u[k]>prev+.39)u[k]=prev+.39;
        if(u[k]<prev-.39)u[k]=prev-.39;
        if(!valid_number(u[k]))return lockout(s,11);
    }
    inside(s,u,1.);
    return APPLIED;
}
