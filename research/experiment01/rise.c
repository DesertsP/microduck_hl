/* Recovery primitive for separate recumbent-state experiments. Timing in
   20 ms ticks. Guards for permission, data health and retry count are outside. */
#include "hold.h"
static void keypose(const double*p,int k,double*out){
    for(int j=0;j<14;j++)out[j]=0.;
    if(k<0)return;
    const double *a=p+64+8*k;
    out[0]=a[0];out[1]=a[1];out[2]=a[2];out[3]=a[3];out[4]=a[4];
    out[5]=a[5];out[6]=a[6];out[7]=a[7];
    for(int j=0;j<5;j++)out[9+j]=-out[j];
}
static int recovery(const double*p,double*s,const double*o,double*u){
    int t=(int)s[0]++-(int)p[0];
    int steps=(int)p[1],cycles=(int)p[2];
    double a[14],b[14];
    if(t<0){for(int i=0;i<14;i++)u[i]=0.;return 0;}
    if(t>=steps*cycles){
        if(s[68]<1.)s[68]=40.;
        hold(p+16,s+64,o,b);
        keypose(p,cycles-1,a);
        double f=(t-steps*cycles+1.)/p[3];if(f>1.)f=1.;
        for(int i=0;i<14;i++)u[i]=a[i]+(b[i]-a[i])*f;
    }else{
        int k=t/steps;
        double f=(t-k*steps+1.)/steps;
        f=f*f*(3.-2.*f);
        keypose(p,k-1,a);keypose(p,k,b);
        for(int i=0;i<14;i++)u[i]=a[i]+(b[i]-a[i])*f;
    }
    for(int i=0;i<14;i++){
        double err=u[i]-s[10+i];
        double inc=clip1(err,p[4]);
        u[i]=s[10+i]+inc;
        s[10+i]=u[i];
    }
    return 0;
}
__declspec(dllexport) int control(const double*p,double*s,const double*o,double*u){
    return recovery(p,s,o,u);
}
