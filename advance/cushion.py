from .cradle import *
from .blend import options,blend_source
def impacts(rows,base):
    original=cost(rows,base)
    short=np.array([r['short'] for r in rows])
    peak=np.array([r['peaks'] for r in rows])
    loads=np.array([r['loads'] for r in rows])
    penalties=(3.6*short[:,0]**2+1.2*short[:,1]**2+.45*short[:,3]**2+
         .55*(peak[:,3]/70.)**2+.32*(loads[:,1]/4.)**2)
    return float(original+penalties.mean()+.14*np.percentile(penalties,95)+
        6.*np.mean([not p['fall'] and r['fall'] for p,r in zip(base,rows)]))
if __name__=='__main__':
    optimize('cradle2',options()[2],3,38,12,46,91240000,blend_source(),table('cradle1'),impacts)
