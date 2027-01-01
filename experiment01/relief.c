#include "hold.h"
#include "relief.h"
__declspec(dllexport) int control(const double*p,double*s,const double*o,double*u){
    relief(p,s,o,u);
    return 0;
}
