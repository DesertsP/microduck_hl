/* Constant affine feedback in each nearest sensor region.
   Explicit sit/rise flag or requested task phase where the task defines one.
   No temporal motion data, stored demonstration or teacher access. */
static void region_motion(const double*p,double*s,int t,const double*o,double*u){
    double z[52];
    for(int i=0;i<48;i++)z[i]=o[i];
    z[5]+=1.;
    if(t>0 && p[22]>0.){
        for(int i=0;i<14;i++)z[34+i]+=p[22]*(s[140+i]-z[34+i]);
    }
    z[48]=z[49]=z[50]=0.;
    if(p[20]==1.)z[48]=t<100?1.:0.;
    if(p[20]==2.){
        double phase=6.283185307179586*t/200.;
        z[48]=cos(phase);z[49]=sin(phase);
    }
    z[51]=1.;
    linear(p+64,1,z,u);
    for(int i=0;i<14;i++){
        s[140+i]=bound(u[i],-2.4,2.4);
        u[i]*=p[21];
    }
}
