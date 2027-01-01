#include "quiet.h"
#include "roll.h"
__declspec(dllexport) int control(const double*p,double*s,const double*o,double*u){
    int t=(int)s[0]++-45;
    if(t<0){for(int j=0;j<14;j++)u[j]=0.;return 0;}
    roll_step(p,t,(int)p[3],s+1,u);
    return 0;
}
