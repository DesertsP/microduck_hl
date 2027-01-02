/* Flamingo study. Compact piecewise-linear joint paths plus optional IMU damping.
  The 14 outputs are position offsets from HOME. Only allowed to run in local sim. */
static double keys[520*16];
static double cfg[32];
API void setpath(const double*path,const double*options){
    memcpy(keys,path,sizeof(keys));memcpy(cfg,options,sizeof(cfg));
}
API int flamingo(const double*p,double*s,const double*o,double*u){
    int rc=detect(s,o,HEALTH);
    if(rc || s[0]!=NORMAL)return FAULT_NO_WRITE;
    int t=s[3800]++;
    double u0[14];
    int j=(int)s[3801];
    while(keys[(j+1)*16]<=t && j<516)j++;
    s[3801]=j;
    const double *a=keys+j*16,*b=a+16;
    double mix=bound((t-a[0])/(b[0]-a[0]),0.,1.);
    for(int i=0;i<14;i++)u[i]=a[1+i]+mix*(b[1+i]-a[1+i]);
    if(t>=55 && t<115){
      double x=sin(3.14159265*(t-55.)/60.);
      double y=exp(-pow((t-79.)/8.,2.));
      u[1]+=cfg[2]*y;u[2]+=cfg[3]*x;u[3]+=cfg[4]*x;u[4]+=cfg[5]*x;
      u[5]+=cfg[6]*x;u[10]+=cfg[7]*y;u[12]+=cfg[8]*x;
      u[4]+=cfg[9]*y;
      if(u[12]>1.539)u[12]=1.539;
    }
    if(t>=92 && t<275){
      double w=bound((t-92.)/17.,0.,1.);
      double pitch=o[3]+.16, rate=o[1];
      u[4]+=w*clip1(cfg[10]*pitch+cfg[11]*rate+cfg[12],.18);
      u[2]+=w*clip1(cfg[13]*pitch+cfg[14]*rate+cfg[15],.21);
      u[3]+=w*clip1(cfg[16]*pitch+cfg[17]*rate+cfg[18],.20);
    }
    if(t>=275 && t<=320){
      double x=sin(3.14159265*(t-275.)/45.);
      double y=exp(-pow((t-284.)/6.,2.));
      u[1]+=cfg[19]*y;u[2]+=cfg[20]*x;u[3]+=cfg[21]*x;u[4]+=cfg[22]*x;
      u[5]+=cfg[23]*x;u[10]+=cfg[24]*y;u[12]+=cfg[25]*x;u[4]+=cfg[26]*y;
    }
    if(t>=282){
      double w=bound((t-282.)/8.,0.,1.);
      double z=clip1(cfg[27]*(o[3]+.027)+cfg[28]*o[1],.19)*w;
      u[4]+=z;u[13]-=z;
    }
    for(int i=0;i<14;i++){
      double d=u[i]-o[34+i],limit=cfg[0];
      u[i]=o[34+i]+clip1(d,limit);
    }
    inside(s,u,1.);
    return APPLIED;
}
