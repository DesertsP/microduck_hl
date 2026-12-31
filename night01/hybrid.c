#include "linear.h"
#include "quiet.h"
API int control(const double *p,double*s,const double*o,double*u){
    int walk=o[48]>.05;
    double x[52];
    for(int i=0;i<48;i++)x[i]=o[i];
    x[5]+=1.;
    double den=bound(o[4]*o[4]+o[5]*o[5],.6,1.4);
    double rate=-(o[1]*o[4]+o[2]*o[5])/den;
    s[0]+=.02*rate;
    s[1]+=.13*(rate-s[1]);
    s[2]=walk?s[2]+1.:0.;
    s[3]=walk?0.:s[3]+1.;
    s[4]+=1.;
    if(walk)s[5]=1.;
    double correction=p[3]-p[4]*s[0]-p[5]*s[1];
    x[48]=walk?o[48]*p[6]+p[7]:0.;
    x[49]=walk?p[8]:0.;
    x[50]=walk?bound(correction,-p[9],p[9]):0.;
    x[51]=1.;
    if(!walk && !s[5] && p[10]>0.){
        quiet(p+64,s+32,o,u);
    }else{
        linear(p,walk,x,u);
    }
    return allocate(u);
}
