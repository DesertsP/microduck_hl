/* Smooth pulse during load transfer and early swing. The intent is to
   make the leading foot selection unambiguous with either IMU latency. */
API int control(const double*p,double*s,const double*o,double*u){
    int status=initial(p,s,o,u);
    if(status)return status;
    if(o[48]>.05 && s[2]>=1. && s[2]<=20.){
        const double*b=p+CFG+52+ROW*((int)p[0]+(int)p[1]);
        int n=(int)p[11];
        if(n)b+=n+2+2*n+n*(n+1);
        double t=s[2];
        double z=(t-4.)/5.;
        double w=(t-11.)/7.;
        double a=1.-z*z;
        double l=1.-w*w;
        if(a<0.)a=0.; if(l<0.)l=0.;
        double g[12];
        for(int j=0;j<12;j++)g[j]=b[j]*a+b[12+j]*l;
        u[0]+=g[0];u[9]+=g[0];
        u[1]+=g[1]+g[5];u[10]+=g[1]-g[5];
        u[2]+=g[2]+g[6];u[11]+=g[2]-g[6];
        u[3]+=g[3]+g[7];u[12]+=g[3]-g[7];
        u[4]+=g[4]+g[8];u[13]+=g[4]-g[8];
        u[5]+=g[9];u[7]+=g[10];u[8]+=g[11];
        if(p[62]>0.){
            for(int i=0;i<14;i++){
                double diff=u[i]-o[34+i];
                double inc=clip1(diff,p[62]);
                u[i]=o[34+i]+inc;
            }
        }
    }
    return allocate(u);
}
