"""Empirical choice of a head- or trunk-sparing posture before impact.
Both options share the post-step survival veto. Fit only on develop.
"""
from .pareto import *
def anchor_x(name):
    a=anchor_rows([name])
    ix,x,fall,eta=after(name)
    rows=np.searchsorted(ix[:,0],np.arange(len(a)))
    assert np.all(ix[rows,1]==[e[3] for e in a])
    return x[rows]
def grow(x,y,rng,depth=4):
    node=np.zeros(((2<<depth)-1,3),'f')
    def visit(ix,d,h):
        m=y[ix].mean()
        node[h]=[-1,0,m]
        if len(ix)<50 or d>=depth:return
        attr=rng.choice(x.shape[1],40,replace=False)
        z=x[ix[:,None],attr]
        pos=np.argsort(z,axis=0)
        f=np.take_along_axis(z,pos,axis=0)
        a=(y[ix[pos]]-m).cumsum(0)
        left=np.arange(1,len(ix)+1)
        loss=(a*a)*(1/left+1/np.maximum(len(ix)-left,1))[:,None]
        loss[:19]=-1.;loss[-20:]=-1.
        loss[:-1][f[1:]==f[:-1]]=-1.
        k,j=np.unravel_index(loss.argmax(),loss.shape)
        if loss[k,j]<=1.e-4:return
        node[h]=[attr[j],f[k,j],0.]
        visit(ix[pos[:k+1,j]],d+1,2*h+1);visit(ix[pos[k+1:,j]],d+1,2*h+2)
    visit(rng.permutation(len(y))[:int(.87*len(y))],0,0)
    return node
def train_selector():
    from .tree import evaluate
    cfg,v=load_run('decision')
    x=anchor_x('develop')
    def loss(a):
        return a[:,4]+.37*a[:,6]+.85*np.maximum(a[:,6]-41.,0)+.18*a[:,7]+.5*np.maximum(a[:,4]-66.,0)
    y=loss(v[:,1])-loss(v[:,2])
    sel=(v[:,0,0]>0)&np.isin([row[-1][0] for row in anchor_rows(['develop'])],[2,3])
    rng=np.random.default_rng(258)
    x,y=x[sel],y[sel]
    trees=[]
    for i in range(40):
        a=grow(x,y,rng);a[:,2]*=.092
        y=y-evaluate(x,a,4)
        trees.append(a)
    folder=OUT/'chooser';folder.mkdir(exist_ok=False)
    np.save(folder/'veto.npy',np.stack(trees))
    print('residual rmse',np.sqrt((y*y).mean()))
def inspect_cut():
    cfg,v=load_run('mix')
    a=anchor_rows(['forecast'])
    z=np.array([int(e[-1][0]) for e in a])
    f=predict('chooser',anchor_x('forecast'))
    base=np.array([r[1]['peaks'] for r in a])
    sel=v[:,0,0]>0
    for q in [-100,-7,-5,-3,-1,0,1,2,3,5,7,9,100]:
        choice=np.where((z==1)|(((z==2)|(z==3))&(f>q)),11,1)
        b=v[np.arange(len(v)),choice][sel]
        print(q,int((choice==11).sum()),np.round(np.percentile(b[:,[4,6,7]],[50,95],axis=0),1).tolist(),np.round(b[:,[4,6,7]].mean(0),1).tolist())
    print('baseline',np.percentile(base[sel],[50,95],axis=0).round(1),base[sel].mean(0).round(1))
if __name__=='__main__':train_selector();inspect_cut()

