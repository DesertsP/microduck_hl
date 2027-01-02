"""Causal features after forward stop, while the recent pitch peak unwinds."""
from . import fused
from .crossing import study
from .entry import *

def proposal(ref,late=30):
    rows0,i,t,p,x,pk=study(ref)
    m=(p[:,1]>0)&(p[:,2]>=6)&(p[:,2]<=late)&(p[:,7]<=.32)&(p[:,9]<.24)&(pk>.057)
    m&=(x[:,0]<.052)&(x[:,0]>-.079)&(x[:,1]<-.56)&(x[:,1]>-2.5)&(x[:,2]<.086)&(p[:,6]<.149)
    m&=(x[:,41]<-.12)&(pk-x[:,0]>.035)&(x[:,4]<=2.)
    return rows0,i[m],t[m],p[m],x[m],pk[m]

def indata(ref):
    r,i,t,p,x,pk=proposal(ref)
    f,w,g,m=mask(r)
    theta=fused.load_fit(); z=x@theta[:,:200].T+theta[:,200]
    def first(sel):
        ids=np.flatnonzero(sel)
        j=ids[np.unique(i[ids],return_index=True)[1]]
        return j
    for label,sel in (('exposed',np.ones(len(x),bool)),('fast',x[:,1]<-1.2),('shift',(x[:,41]<-.4)&(x[:,0]<0)),
                    ('onward',z[:,0]>.35),('crest',z[:,1]>.40),('both',(z[:,0]>.30)&(z[:,1]>.35))):
        j=first(sel);a=i[j]
        print(ref,label,len(j),f[a].sum(),(g&w)[a].sum(),g[a].sum(),(m&f)[a].sum(),flush=True)
    j=first(np.ones(len(x),bool));a=i[j]
    return np.column_stack((x[j],z[j],pk[j],p[j,2],p[j,6],p[j,9])),f[a]
if __name__=="__main__":
    d=[indata(ref) for ref in REFS]
    x=np.concatenate([x0 for x0,_ in d]);f=np.concatenate([y for _,y in d])
    gap=(np.mean(x[f],0)-np.mean(x[~f],0))/np.maximum(x.std(0),1.e-8)
    for j in np.argsort(-abs(gap))[:22]:
        print(int(j),round(gap[j],2),np.round(np.percentile(x[f,j],[15,50,85]),3),np.round(np.percentile(x[~f,j],[15,50,85]),3))

