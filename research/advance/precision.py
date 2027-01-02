from .crouch import *
from impulse import regress
def precision(src,threshold=.19):
    key='API int candidate(const double*p,double*s,const double*o,double*u){'
    assert src.count(key)==1
    extra=(DIR/'precision.c').read_text(encoding='utf-8-sig').replace('PRECISE_TILT',str(threshold))
    return src.replace(key,key+'\n'+extra)
if __name__=='__main__':
    activate_guard()
    regress.OUT=STORE
    base=assisted(update(build(get('integrate',61)),launch()))
    for i,t in enumerate((.19,.145,.26)):
        src=precision(base,t)
        checks(src)
        regress.regression('slow'+str(i),src,91280000,6,2)

