/* f[0] time on recovery feedback, f[1] continuous motion blend,
   f[2] upright count, f[3] release, f[4..17] raw action history. */
static int fused_walk(const double*p,double*s,const double*o,double*u){
    double z[61];memcpy(z,o,sizeof(z));
    double risk=hypot(o[3]+.045*o[1],o[4]-.045*o[0]);
    double exposure=bound((risk-F[17])/.18,0.,1.);
    double ease=1.-F[18]*exposure;
    for(int i=48;i<51;i++)z[i]*=ease;
    if(z[48]<-.02)z[50]+=F[19]*clip1(o[2],1.);
    if(F[48]>0. && s[3753]){
        /* Only modify a live velocity. A zero command stays zero. */
        double usable=bound(1.-2.*risk,0.,1.);
        if(fabs(z[50])>.08)z[50]*=1.+usable*F[52];
        else if(fabs(z[49])>.02)z[49]*=1.+usable*F[49];
        else z[48]*=1.+usable*(z[48]<0.?F[50]:F[51]);
    }
    int rc=soft_walk(p,s,z,u);
    if(rc)return rc;
    if(exposure>0.){
        pressure(o,u,F[20]*exposure);
        double neck=F[21]*bound((risk-.27)/.25,0.,1.);
        u[5]+=neck*clip1(-o[3]-.08*o[1],.5);
    }
    if(F[31]!=0. && exposure>0.){
        double a[14],knobs[3]={0.,F[1],F[2]};
        local_flow(o,a,knobs);
        for(int i=0;i<14;i++){
            double goal=o[34+i]+((i>=5&&i<=8)?.5:.7)*(clip1(a[i],3.)-o[34+i]);
            u[i]+=F[31]*exposure*clip1(goal-u[i],.18);
        }
    }
    if(F[35]>0.)step_bias(s,o,u,exposure);
    if(F[22]>.5)inside(s,u,1.);
    return rc;
}
API int candidate(const double*p,double*s,const double*o,double*u){
    return F[0]<0.?soft_walk(p,s,o,u):fused_walk(p,s,o,u);
}
static int rise_flow(const double*p,double*s,double*o,double*u,int flags,int go){
    double *r=s+3600,*f=s+3750;
    if((flags&REQUIRED)!=REQUIRED){
        if(f[0])return block_r(s,2);
        return WAIT_NO_WRITE;
    }
    if(!f[0]){
        for(int j=0;j<14;j++)f[4+j]=o[34+j];
        s[0]=NEUTRAL;s[2]=r[6]=1.;
    }else s[0]=RISE;
    f[0]++;
    double risk=hypot(o[3]+F[10]*o[1],o[4]-F[10]*o[0]);
    double up=bound((-o[5]-F[3])/(1.-F[3]),0.,1.);
    double target=go?bound(up*(1.-risk*F[4]),0.,1.):0.;
    f[1]=go?f[1]+F[5]*(target-f[1]):0.;
    double x[51],raw[14],kk[3]={0.,F[1],F[2]};
    memcpy(x,o,sizeof(x));
    for(int i=0;i<14;i++)x[34+i]=f[4+i];
    for(int i=48;i<51;i++)r[i-35]=x[i]=o[i]*f[1];
    if(f[1]>.001)r[0]=RETURN_R;
    else r[0]=DOWN_R;
    local_flow(x,raw,kk);
    for(int j=0;j<14;j++){
        double alpha=(j>=5&&j<=8)?F[6]:F[7];
        f[4+j]=clip1(raw[j],3.);
        u[j]=o[34+j]+alpha*(f[4+j]-o[34+j]);
    }
    pressure(o,u,up*F[8]);
    u[5]+=F[32]*(1.-up)*clip1(o[3]+.06*o[1],.6);
    u[6]+=F[33]*(1.-up)*clip1(o[4]-.06*o[0],.6);
    inside(s,u,1.);
    double radial=(o[3]*o[1]-o[4]*o[0])/fmax(.08,hypot(o[3],o[4]));
    if(o[5]<-.94 && risk<.22 && (F[43]<=0. || radial<F[43]))f[2]++;
    else f[2]=0.;
    if(F[44]>0. && f[0]>F[44] && up<.2){
        /* A stalled turn can use an attitude-dependent tuck. */
        double h=bound((f[0]-F[44])/28.,0.,1.)*(1.-5.*up);
        for(int i=0;i<14;i++)u[i]+=h*F[45]*clip1(-u[i],.3);
    }
    if(F[46]>0. && f[2]>0.){
        double ease=bound(f[2]/F[9],0.,1.);
        for(int j=0;j<14;j++)u[j]+=ease*F[46]*(o[34+j]-u[j]);
    }
    if(F[48]>0.){
        /* Break a stalled roll by temporarily removing stored torque. Never
           releases ownership, re-arms the attempt or changes task validity. */
        double *v=s+3780;
        double rate=hypot(o[0],o[1]);
        if(f[0]>=F[48] && o[5]>-.74 && rate<1.6)v[0]++;
        else v[0]=0.;
        if(v[0]>7. && v[1]<=0.){v[1]=64.;v[0]=0.;}
        if(v[1]>0.){
            double a=bound(fmin((64.-v[1])/8.,(v[1]-30.)/9.),0.,1.);
            a*=bound((o[5]+.86)/.32,0.,1.);
            for(int j=0;j<14;j++){
                double aim=(j==5?F[55]:0.);
                double unload=o[34+j]+clip1(aim-o[34+j],F[54]);
                u[j]+=a*(unload-u[j]);
                f[4+j]+=a*(u[j]-f[4+j]);
            }
            v[1]--;
        }
        if(rate>F[53] && radial>.14)f[2]=0.;
        inside(s,u,1.);
    }
    if(f[2]>=F[9]){
        s[0]=RECOVERED; s[6]=f[2]; f[3]=1.;
    }
    if(f[0]>420. && !f[3])return block_r(s,3);
    return APPLIED;
}

