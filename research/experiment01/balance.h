/* Independent bilateral balance policy. x axis forward, gyro Y pitch,
   projected gravity X ~ pitch, Y ~ negative roll. State is zero at reset. */
#include <math.h>
static double guard(double x,double a){return x>a?a:(x< -a?-a:x);}
static void balance(const double *p,double *s,const double *o,double *u){
    double alpha=p[12];
    s[0]+=alpha*(o[3]-s[0]);
    s[1]+=alpha*(-o[4]-s[1]);
    s[2]+=alpha*(o[1]-s[2]);
    s[3]+=alpha*(o[0]-s[3]);
    s[4]+=1;
    double phase=s[4]/p[13];
    if(phase>1)phase=1;
    double pitch=guard(s[0],.18),roll=guard(s[1],.15);
    double gyro=guard(s[2],1.5);
    double p0=guard(pitch*p[5]+gyro*p[6],.24);
    double p1=guard(pitch*p[7]+gyro*p[8],.22);
    double p2=guard(pitch*p[9]+gyro*p[10],.22);
    double r0=guard(roll*p[11]+s[3]*p[14],.13);
    u[0]=u[9]=u[7]=0;
    u[1]=p[0]*phase+r0;u[10]=-p[0]*phase+r0;
    u[2]=p[1]*phase+p1;u[11]=-u[2];
    u[3]=p[2]*phase;u[12]=-u[3];
    u[4]=p[3]*phase+p2;u[13]=-u[4];
    u[5]=p[4]*phase+p0;u[6]=p[15]*phase;
    u[8]=guard(roll*p[16],.24);
}
