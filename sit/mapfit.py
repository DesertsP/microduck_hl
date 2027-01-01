from .motion import *
from .guarded import CACHE
from .review import read
def source(reg):
    xy=np.load(CACHE/'latent.npz')['xy'].astype(float)
    edge=[*range(0,32),32,35,39,44,50,60,75]
    stages=[]
    for lo,hi in zip(edge,edge[1:]+[100]):
        a=xy[:,lo:hi].reshape(-1,62)
        x,y=a[:,:48],a[:,48:]
        z=x-x.mean(0)
        scale=np.r_[[1.]*3,[.1]*3,[.12]*14,[3.]*14,[.18]*14]
        K=np.linalg.solve(z.T@z+reg*len(x)*np.diag(scale**2),z.T@(y-y.mean(0)))
        stages.append((x.mean(0),y.mean(0),K))
    x,y,K=zip(*stages)
    def emit(arr):
        return json.dumps(np.array(arr).round(7).tolist(),separators=(',',':')).replace('[','{').replace(']','}')
    base=(HERE/'settle.c').read_text().replace('static int assist(', 'static int baseline(').replace('gains[5]!=3','1').replace('gains[5]!=2','0').replace('gains[5]>1','1').replace('gains[4]','9.').replace('dir*gains[i]*scale','dir*posterior_gains[i]*scale')
    return 'static const double posterior_gains[4]={.05,-.07,-.19,0};\n'+base+f'#define STAGES {len(edge)}\nstatic const int edge[]={emit(edge)};\nstatic const double input0[][48]={emit(x)},offset[][14]={emit(y)},coeff[][48][14]={emit(K)};\n'+(HERE/'map.c').read_text()
def screen():
    meta=json.loads((HERE/'guarded.json').read_bytes())
    return [tuple(k) for i,(k,g) in enumerate(meta) if g['parent'][0] or g['teacher'][0] or i%14==0]
if __name__=='__main__':
    cfg={'stock':[0]*6,'parent':[-1,0,0,0,0,1]}
    for cutoff in [20,45,80]:
        for gain in [.9,1.,1.05]:
            cfg[f'{cutoff}-{gain}']=[.09,gain,2,1,cutoff,1]
    launch('mapped',screen(),cfg,source(.0005),9,'unified')
