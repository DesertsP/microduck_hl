from .catch import *
def controller_for(params,src=None):
    if not src:src=fused()
    return with_catch(src,params).split('/* Supervisory ABI')[0].replace('static int landing_r','static int landing_r')
def managed(params,src=None):
    if not src:src=fused()
    # Produce the complete API. The mock client is linked separately.
    return with_catch(src,params)
def compare_rise(name,params,workers=7):
    src=managed(params)
    rec.service=lambda s:s
    # rec.batch also imports in spawned processes. Use a distinct marker.
    rec.batch(name,src,tasks(8173000,1296),workers)
    original=read('reentry')
    lost=[];saved=[]
    for (c,k,f,a),(d,g,x,b) in zip(original,read(name)):
        assert c==d
        u,z=a['test'],b['test']
        if u['up']>=0 and z['up']<0:lost.append(c)
        if u['up']<0 and z['up']>=0:saved.append(c)
    print('rise saved',len(saved),'lost',len(lost),lost[:3],flush=True)
if __name__=='__main__':
    compare_rise('landing1',[.05,.14,.8,78,40,.3,1.,.03],6)

