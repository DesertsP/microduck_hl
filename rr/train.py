from rr.learn import read,fit
import numpy as np
from pathlib import Path
a,ca=read('new');b,cb=read('more')
x=np.concatenate([a,b]);items=ca+cb
with (Path(__file__).parent/'preload.h').open('w') as f:
    for j,m in ((18,8),(26,4)):
        r,w=fit(x,items,j,m)
        f.write('static const double score%d[41]={%s};\n'%(j,','.join(format(v,'.15g') for v in w)))
