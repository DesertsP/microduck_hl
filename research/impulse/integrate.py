from .combine import *
from .rise_grid import managed
from .recovery import batch,tasks
def draft(which=3):
    return managed([.05,.14,.8,78,40,.30,1.,.03],locked(strategy(),variants()[which]))
def compare(name='combined'):
    data=read('precheck');rr=read(name)
    parts=[]
    for (c,z),(cc,r) in zip(data,rr):
        assert c==cc
        parts.append((c,z['full_base'],z['full_test'],r['full_test']))
    for k in ['all']+list(COMMANDS):
        p=[(b,z,r) for c,b,z,r in parts if k in ('all',c[1])]
        print(k,np.sum([[b['fall'],z['fall'],r['fall'],b['fall'] and r['success'],not b['fall'] and r['fall'],b['success'] and not r['success'],
              z['fall'] and not r['fall'],not z['fall'] and r['fall'],not b['fall'] and r['hash']!=b['hash']] for b,z,r in p],axis=0))
    print([(c,b['tilt']) for c,b,z,r in parts if r['fall'] and not b['fall']])
if __name__=='__main__':
    src=draft()
    execute('combined',grid(8192000,1728,[.20,.33,.42,.51,.6,.71]),['test','execution'],['full'],9,src)
    compare()
    batch('link',src,tasks(8210000,864),8)

