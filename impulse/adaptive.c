/* Stage 1. Predict the next 320 ms under continued parent control.
 * Stage 2. If warranted, start a corrective step and decay back to gait.
 * The parent guard is authoritative, even on the first frame of a fall. */
static int save_r(const double*p,double*s,const double*o,double*u,const double*k){
    int rc=adaptive(p,s,o,u);
    if(rc || s[0]!=NORMAL)return rc;
    double *a=s+3300,x[80];
    history_r(o,a+32,x);
    double tilt=sqrt(o[3]*o[3]+o[4]*o[4]);
    double level=x[0]*.2;
    double m=level>.11&&tilt>.055?margin_r(x):-50.;
    a[4]=m;
    if(!a[2] && m>k[0] && level>k[1] && tilt>k[2]){
        a[2]=k[3];a[3]=0.;
        a[6]=m;a[7]=level;
    }
    if(a[2]<=0.)return rc;
    double v[14],obs[61];
    memcpy(obs,o,sizeof(obs));
    for(int i=48;i<51;i++)obs[i]*=k[5];
    emergency(obs,v);
    double weight=bound(a[2]/10.,0.,1.)*k[7];
    for(int j=0;j<14;j++){
        double z=v[j];
        if(j>=5&&j<=8)z=u[j]+(1.-k[6])*(z-u[j]);
        double aim=u[j]+weight*(z-u[j]);
        u[j]=o[34+j]+clip1(aim-o[34+j],k[4]);
    }
    a[0]++;a[2]--;a[3]++;
    if(allocate(u))return lockout(s,10);
    inside(s,u,1.);
    return rc;
}
