from .qpanel import *
from .compare import nn
def fit(reg=.01,wide=1,clean=False):
    stack=np.load(ROOT/'runs/seat_teacher/examples.npz')['xy'].astype(float)
    if clean:
        stack=stack[(abs(stack[:,54])<.9)&(abs(stack[:,40])<.9)]
    edge=[*range(-100,-65,3*wide),-65,-56,-42,-15, *range(0,30,wide),30,33,38,45,60,85]
    xx=[];yy=[];kk=[]
    for lo,hi in zip(edge,edge[1:]+[200]):
        rows=stack[(stack[:,0]>=lo)&(stack[:,0]<hi)]
        x=rows[:,1:49];y=rows[:,49:]
        xx.append(x.mean(0));yy.append(y.mean(0))
        z=x-xx[-1]
        scale=np.r_[[1.]*3,[.1]*3,[.12]*14,[3.]*14,[.18]*14]
        kk.append(np.linalg.solve(z.T@z+reg*len(x)*np.diag(scale**2),z.T@(y-yy[-1])))
    def emit(arr):
        return json.dumps(np.array(arr).round(7).tolist(),separators=(',',':')).replace('[','{').replace(']','}')
    return f'#define NPHASE {len(edge)}\nstatic const int edge[]={emit(edge)};\nstatic const double xbar[][48]={emit(xx)},mean[][14]={emit(yy)},K[][48][14]={emit(kk)};\n'+(HERE/'motion.c').read_text()
def keys_for(name):
    return list(map(tuple,nn(name)[0]['keys']))
if __name__=='__main__':
    cfg={'stock':[0]*6,'time':[1,0,0,1,58,1],'rise':[0,1,1,2,58,1],
         'both':[1,1,1,2,58,1],'low':[1,.8,.8,1,58,1],'up':[1,1,1.06,2,58,1]}
    launch('motion1',keys_for('nndev'),cfg,fit(),10,'unified')
