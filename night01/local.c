/* Gain-scheduled affine control. Coefficients from local least-squares fits
 * to development sensor/command logs, never from network parameters.
 * No environment or simulator linkage. */
#include <math.h>
#define API __declspec(dllexport)
#define N 52
#define ROW (N*15)
#define CFG 64
static double bound(double x,double a,double b){return x<a?a:(x>b?b:x);}
static void schedule(const double *rows,const double *scale,int n,int k,
                     const double *x,double *u){
    double d[9], z[N], sum=0;
    int nearest[9];
    int i,j,a,b;
    for(j=0;j<N;j++)z[j]=x[j]*scale[j];
    for(j=0;j<k;j++){d[j]=1e40;nearest[j]=0;}
    for(i=0;i<n;i++){
        const double* p=rows+i*ROW;
        double q=0;
        for(j=0;j<N;j++){double delta=z[j]-p[j]; q+=delta*delta;}
        if(q>=d[k-1])continue;
        for(j=k-1;j>0&&q<d[j-1];j--){d[j]=d[j-1];nearest[j]=nearest[j-1];}
        d[j]=q; nearest[j]=i;
    }
    for(b=0;b<14;b++)u[b]=0.;
    for(i=0;i<k;i++){
        const double *g=rows+ROW*nearest[i]+N;
        double w=1./(d[i]+1e-7);
        sum+=w;
        for(a=0;a<N;a++){
            double f=w*x[a];
            for(b=0;b<14;b++)u[b]+=f*g[a*14+b];
        }
    }
    for(b=0;b<14;b++)u[b]/=sum;
}
API int control(const double *p,double *s,const double *obs,double *raw){
    int i, walk=obs[48]>.05;
    double x[N];
    for(i=0;i<48;i++)x[i]=obs[i];
    x[5]+=1.;
    double rate=-obs[0]*obs[3]-obs[1]*obs[4]-obs[2]*obs[5];
    s[0]+=.02*rate;
    s[1]+=.13*(rate-s[1]);
    double correction=p[3]-p[4]*s[0]-p[5]*s[1];
    x[48]=walk?obs[48]*p[6]+p[7]:0.;
    x[49]=walk?p[8]:0.;
    x[50]=walk?bound(correction,-p[9],p[9]):0.;
    x[51]=1.;
    const double *scale=p+CFG;
    const double *table=scale+N;
    int bins=(int)p[0], k=(int)p[2];
    if(!walk){table+=ROW*bins;bins=(int)p[1];}
    if(k<1||k>8||bins<k)return 1;
    schedule(table,scale,bins,k,x,raw);
    /* Constrained joint command allocation in radians relative to home.
       Keep a margin within the hardware and MJCF intersection. */
    for(i=0;i<14;i++){
        double lo=-.85,hi=.85;
        if(i==0){lo=-.43;hi=.51;}
        if(i==9){lo=-.51;hi=.43;}
        if(i==1){lo=-.295;hi=.47;}
        if(i==10){lo=-.47;hi=.295;}
        if(i==5)hi=.69;
        if(i==8){lo=-.34;hi=.34;}
        if(i==4)hi=.76;
        if(i==13)lo=-.76;
        if(!(fabs(raw[i])<10.))return 1;
        raw[i]=bound(raw[i],lo,hi);
    }
    return 0;
}
