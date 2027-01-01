/* Impulse research. S[3300:3332] is reserved for emergency intervention.
   Indices 0,1 count requested frames, not physical footfalls. */
static double forecast_r(const double *o,double horizon){
    double x=o[3]+horizon*o[1],y=o[4]-horizon*o[0];
    return sqrt(x*x+y*y);
}
static int save_r(const double*p,double*s,const double*o,double*u,const double*k){
    int rc=adaptive(p,s,o,u);
    if(rc || s[0]!=NORMAL)return rc;
    double *a=s+3300;
    double level=forecast_r(o,k[1]),tilt=forecast_r(o,0.);
    if(level>k[0] && tilt>k[2]){
        a[2]=k[3];a[3]=0.;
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
