from .experiments import *
from .local import raw
def local_source(tag):
    n,x=raw(tag)
    values=',\n'.join(','.join(format(z,'.9g') for z in row) for row in x.reshape(-1,3)) if len(x)%3==0 else ','.join(map(str,x))
    return f'\n#define REGIONS {n}\nstatic const float region_data[]={{\n{values}\n}};\n'+cfile('regions')
def code(tag,addon='',fn='rescue'):
    return parent()+local_source(tag)+addon+'\n'+cfile(fn)+"""
static double params_r[64];
API void configure_r(const double *k){memcpy(params_r,k,sizeof(params_r));}
API int candidate(const double*p,double*s,const double*o,double*u){
    return save_r(p,s,o,u,params_r);
}
"""
if __name__=='__main__':
    tag=sys.argv[1]
    tests('probe_'+tag,code(tag),high(576),[[q,.05,q*.42,42,.39,1,h,w] for q,h,w in [
        (.25,0,1),(.25,0,.75),(.18,0,.85),(.25,1,.85),(.25,0,.9)]],3)

