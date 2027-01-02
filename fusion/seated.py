"""Sitstand imitation uses measured motion, never unbounded raw ONNX requests."""
from .build import *
def train():
    d=np.load(out/'exact.npz')
    ok=d['labels'][:,2].astype(bool)
    x=d['seat'][ok,0,:,:]
    # Track how successful teachers move the joints 80 ms later.
    w=[]
    for t in range(0,165,15):
        f=x[:,t:t+15,16:36].reshape(-1,20).astype('d')
        q=np.column_stack([np.ones(len(f)),f])
        y=x[:,t+4:t+19,22:36].reshape(-1,14)-f[:,6:]
        mat=q.T@q
        w.append(np.linalg.solve(mat+.012*np.diag(np.diag(mat)+1),q.T@y))
    a=np.array(w)
    assert np.isfinite(a).all()
    (out/'seat.inc').write_text('static const double offsets[11][21][14]={'+','.join('%.12g'%v for v in a.flat)+'};\n')
    print('usable',sum(ok),a.shape)
if __name__=='__main__':train()
