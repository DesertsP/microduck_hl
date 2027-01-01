"""Early responses on moving demonstrations, vetoes and high-scoring near misses."""
from .integrate import *
def critical():
    chosen=[]
    for c,r in read('reference_cases'):chosen.append((c,r['full_base']))
    for bank in ['margin','bank']:
        rows=read(bank)
        ix,x,fall,e=signals(bank)
        v=np.load(CACHE/(bank+'_votes.npz'))
        g=np.load(CACHE/(bank+'_leader.npy'))
        q=(v['t']+g)*.5
        where=(~fall[ix[:,0]])&(q>=.65)&(v['r']>=-.5)
        ids=np.unique(ix[where,0])
        chosen.extend(rows[i] for i in ids if rows[i][0][1]!='stand')
    return chosen
def evaluate():
    v=variants()[3]
    opts=[]
    for m,vote,trim in [(1.,3.5,0.),(.5,2.95,0.),(.25,2.5,0.),(0.,2.,0.),(-.5,1.25,0.),(-.5,.8,0.),(1.,3.5,.28),(1.,3.5,.55),(.5,3.,.4),(.25,2.6,.35)]:
        a=v.copy();a[0]=m;a[1]=vote;a[33]=trim;a[34]=.9
        opts.append(a)
    tests('aggressive',strategy(),critical(),opts,5)
if __name__=='__main__':evaluate()

