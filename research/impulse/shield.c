/* Protective commands are blended BEFORE the existing write interlock.
 * No fault override. The last target stays in force on no-write frames. */
static int direction_r(const double*o,double horizon,double*sy,double*n){
    double a=o[3]+horizon*o[1],b=o[4]-horizon*o[0];
    *n=sqrt(a*a+b*b);*sy=b<0.?-1.:1.;
    double f=a/fmax(*n,.001);
    return f>.92388?0:f>.38268?1:f>-.38268?2:f>-.92388?3:4;
}
static int protect_r(double*s,const double*o,double*u,const double*g,double sign){
    double *a=s+3450;
    double target[14];
    /* Mirroring swaps the leg blocks and their joint signs. */
    for(int j=0;j<14;j++){
        if(j>=5&&j<=8)target[j]=g[4+j]*(j>=7?sign:1.);
        else target[j]=sign>0.?g[4+j]:-g[4+(j<5?j+9:j-9)];
    }
    for(int j=0;j<14;j++){
        double mix=(j>=5&&j<=8?g[2]:g[3]);
        double z=u[j]+mix*(target[j]-u[j]);
        u[j]=o[34+j]+clip1(z-o[34+j],.39);
    }
    a[0]++;s[3301]++;
    if(allocate(u))return lockout(s,10);
    inside(s,u,1.);
    return APPLIED;
}
static int save_r(const double*p,double*s,const double*o,double*u,const double*k){
    int rc=step_r(p,s,o,u,k);
    if(rc || s[0]!=NORMAL)return rc;
    double *a=s+3450;
    double tilt=sqrt(o[3]*o[3]+o[4]*o[4]);
    double sign,magnitude;
    int sector=direction_r(o,.038,&sign,&magnitude);
    if(tilt<.17)a[8]=0.;
    if(!a[8]){
        if(tilt<.21 || magnitude<.305 || (s[3302]<=0. && tilt<.475) || o[3]*o[1]-o[4]*o[0]<0.)return rc;
        a[8]=sector+1.;a[9]=sign;
    }
    const double*g=protect_params(k,(int)a[8]-1);
    if(!a[0]){
        if(tilt<g[1] || magnitude<g[0] || (s[3302]<=0.&&tilt<.475))return rc;
        if(o[3]*o[1]-o[4]*o[0]<0.)return rc;
        a[1]=a[8]-1.;a[2]=a[9];a[3]=tilt;a[4]=magnitude;
    }else if(tilt<.20 || (tilt<.39 && magnitude<tilt-.035)){
        a[0]=0.;return rc;
    }
    return protect_r(s,o,u,g,a[2]);
}

