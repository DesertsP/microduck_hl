/* Causal legged odometry from a polynomial time average of onboard signals.
   s[0] is corrected integrated heading, s[1] filtered yaw rate. */
#include "linear.h"
#include "quiet.h"

static void estimate(const double*p,double*s,const double*o,double rate){
    int i,j,n=(int)p[11];
    double z[80],a,b,c,dy=0,dw=0;
    const double *scale=p+CFG+52+ROW*((int)p[0]+(int)p[1]);
    const double *g=scale+n;
    for(i=0;i<49;i++)z[i]=o[i];
    z[5]+=1.;
    if(n>49){
        for(i=0;i<3;i++)z[49+i]=o[i]-s[128+i];
        for(i=20;i<34;i++)z[52+i-20]=o[i]-s[128+i];
        if(n>66)for(i=34;i<48;i++)z[66+i-34]=o[i]-s[128+i];
        for(i=0;i<48;i++)s[128+i]=o[i];
    }
    if(s[2]>20.){
        for(i=0;i<n;i++)z[i]*=scale[i];
        dy=*g++;dw=*g++;
        for(i=0;i<n;i++){dy+=z[i]*(*g++);dw+=z[i]*(*g++);}
        for(i=0;i<n;i++){
            a=b=0.;
            for(j=i;j<n;j++){a+=z[j]*(*g++);b+=z[j]*(*g++);}
            dy+=a*z[i];dw+=b*z[i];
        }
    }
    s[15]=dy;s[16]=dw;
    double fade=(s[2]-30.)/50.;
    if(fade>1.)fade=1.;
    if(fade<0.)fade=0.;
    s[17]=fade;s[18]=p[16];
    s[6]+=p[16]*(fade*dw-s[6]);
    s[7]+=p[17]*(fade*dy-s[7]);
    double err=bound(s[6],-.08,.08);
    s[0]+=.02*(rate+p[12]*err);
    c=bound(s[0],-.35,.35);
    double vx=o[48]*.74;
    s[8]+=.02*(vx*c+p[13]*s[7]);
    s[8]=bound(s[8],-.6,.6);
}
API int control(const double *p,double*s,const double*o,double*u){
    int walk=o[48]>.05;
    double x[52];
    for(int i=0;i<48;i++)x[i]=o[i];
    x[5]+=1.;
    double den=bound(o[4]*o[4]+o[5]*o[5],.6,1.4);
    double rate=-(o[1]*o[4]+o[2]*o[5])/den;
    s[1]+=.13*(rate-s[1]);
    s[2]=walk?s[2]+1.:0.;
    s[3]=walk?0.:s[3]+1.;
    s[4]+=1.;
    if(walk){
        s[5]=1.;
        if(p[11]>0.)estimate(p,s,o,rate);
        else s[0]+=.02*rate;
    }else{
        s[0]+=.02*rate;
        s[6]=s[7]=s[8]=0.;
        if(s[3]>50. && s[5])s[0]*=.95;
    }
    double correction=p[3]-p[4]*s[0]-p[5]*s[1]-p[14]*s[8]-p[15]*s[7];
    x[48]=walk?o[48]*p[6]+p[7]:0.;
    x[49]=walk?p[8]:0.;
    x[50]=walk?bound(correction,-p[9],p[9]):0.;
    x[51]=1.;
    if(!walk && !s[5] && p[10]>0.)quiet(p+64,s+32,o,u);
    else linear(p,walk,x,u);
    return allocate(u);
}
