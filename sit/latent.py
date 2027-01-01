"""Reconstruct private unfiltered references only for simulated teacher examples."""
from .guarded import *
def samples():
    data=np.load(CACHE/'guard.npz')['x'][:,1]
    meta=json.loads((HERE/'guarded.json').read_bytes())
    x=data[[not g['teacher'][0] for k,g in meta]].copy()
    model=sm.model('sitstand')
    pad=np.zeros(61,dtype='f')
    for i,row in enumerate(x):
        for j,o in enumerate(row):
            pad[:34]=o[:34]
            if not j:pad[34:48]=o[34:48]
            o[34:48]=pad[34:48]
            pad[34:48]=model(pad)
            o[48:]=pad[34:48]
    print(x.shape)
    print(np.percentile(x[:,:,53],[0,1,5,95,100]))
    np.savez(CACHE/'latent.npz',xy=x)
if __name__=='__main__':samples()
