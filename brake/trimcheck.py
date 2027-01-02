"""Reuse exact selection prehistories for late timing ablations; no pooling."""
from .trim import *
from . import qualify
def launch(n):
    cfg=options()
    screen.install=qualify.init
    for src,dst,mode in [('qualify_delay','trim_delay','high'),('qualify_fir','trim_fir','fir')]:
        rows=read(src,OUT)
        run(dst,[k for k,g in rows],cfg,n,profile=mode,ref=src,module='reflex3.c')
        for (k,g),(h,v) in zip(rows,read(dst,OUT)):
            assert k==h and g['R6']['hash']==v['R6']['hash'] and g['A4t104']['hash']==v['A4t104']['hash']
if __name__=='__main__':launch(int(sys.argv[1]))
