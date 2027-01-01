#include "hold.h"
__declspec(dllexport) int control(const double*p,double*s,const double*o,double*u){
    hold(p,s,o,u);
    return 0;
}
