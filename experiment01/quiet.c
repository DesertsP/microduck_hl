#include "quiet.h"
__declspec(dllexport) int control(const double *p,double *s,const double *o,double *u){
    quiet(p,s,o,u);
    return 0;
}
