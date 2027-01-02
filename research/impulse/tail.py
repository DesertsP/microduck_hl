from .dynamic import *
def tail(v,body,leg,escape):
    head,neck,trunk,feet=np.moveaxis(v[:,:,4:8],-1,0)
    risk=head+.75*np.maximum(0,head-60)+.7*neck+body*trunk+.85*np.maximum(0,trunk-36)
    risk+=leg*feet+.55*np.maximum(0,feet-40)
    risk+=.72*v[:,:,8]+.43*v[:,:,10]+.65*v[:,:,17]+3.*v[:,:,16]+.4*v[:,:,18]
    risk+=6.*(v[:,:,3]>.05)+120.*np.maximum(0,v[:,:,3]-.05)
    return risk+escape*v[:,:,0]+22.*(head>.2)
def improve():
    init=learned('care2')
    init[3]=(init[2]+init[4])*.5
    init[3,9:13]=init[4,9:13]
    init[2,9:13]=[.1,-.36,.54,-.1]
    train('care3',epochs=34,N=23,count=34,workers=8,body=.89,leg=.35,seed=285,source=dynamic(),
          initialize=init,condition=5.,penalty=300,loss=tail)
    tables=[learned('care2')]+[np.array(history('care3')[i]['mu']) for i in [10,18,26,33]]
    compare('third',tables,source=dynamic())
if __name__=='__main__':improve()

