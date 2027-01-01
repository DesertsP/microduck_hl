from .tree import *
def describe(name,tag='risk2',veto='trees'):
    ix,x,fall,eta=signals(name)
    r=estimate(x,tag)
    t=predict(veto,x)
    np.savez(CACHE/(name+'_votes.npz'),r=r,t=t)
    held=np.arange(len(fall))%30>=24 if name=='margin' else np.ones(len(fall),bool)
    print(name,held.sum(),fall[held].sum(),flush=True)
    result=[]
    for a,b in [(0,-99),(1,-99),(2,-99),(3,-99),(4,-99),(-99,2),(-99,3),(-99,4),(0,1),(1,2),(1,3),(2,3),(2,4),(3,4)]:
        sel=(r>a)&(t>b)&held[ix[:,0]]
        _,ind=np.unique(ix[sel,0],return_index=True)
        j=np.flatnonzero(sel)[ind]
        yes=fall[ix[j,0]]
        line=[a,b,int(yes.sum()),int((~yes).sum()),np.round(np.percentile(x[j[yes],0]*.2,[25,50,75]),3).tolist(),float(np.median(eta[j[yes]]))]
        print(line,flush=True)
        result.append(line)
    (OUT/veto/(name+'.json')).write_text(dump(result))
if __name__=='__main__':
    while not (OUT/'margin/end.json').exists():time.sleep(10)
    fit('margin','risk2',spec=(0,1,2,5,9,10,11),ridge=.00004,n=290000,horizon=19)
    learn('margin','trees',n=375000,rounds=160)
    describe('margin')
    describe('bank')

