from .precision import *
from .blend import *
def sweep_slow():
    enable_mix()
    regress.OUT=STORE
    base=assisted(update(build(options()[1]),launch()))
    for i,t in enumerate((None,.155,.175,.195,.215,.235)):
        src=base if t is None else precision(base,t)
        checks(src)
        regress.regression('fine'+str(i),src,91283000,10,2)
if __name__=='__main__':sweep_slow()
