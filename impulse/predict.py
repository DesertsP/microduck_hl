from .candidate import *
FORECAST=[1.,3.5,.056,50,.39,1.,0.,.96,0.,0.,0.,0.,0.,.43,0.,.48,.18,.05,-.13,1.11,.70,.26,.50,1.65]
def leadcode():
    return cfile('lead')+render_tree('lead','advance_r')
def model(fn='predict',extra=''):
    return build(fn,leadcode()+extra)
def validate(name='forecast',src=None):
    if src is None:src=locked(model(),FORECAST)
    execute(name,grid(8155000,1296,[.25,.4,.55,.68]),['test'],['full'],9,src)
    org=read('sector')
    pairs=read(name)
    for actor in ['full_base','full_test']:
        print(actor)
        parts=[]
        for (c,z),(cc,t) in zip(org,pairs):
            assert c==cc
            a=z[actor];b=t['full_test']
            parts.append([c,(a['fall'],b['fall'],a['fall'] and not b['fall'],not a['fall'] and b['fall'],a['fall'] and b['success'],a['success'] and not b['success'])])
        for task in ['all']+list(COMMANDS):
            print(task,np.sum([u for c,u in parts if task in ('all',c[1])],axis=0))
if __name__=='__main__':
    validate()
    execute('develop',grid(8160000,2160,[.22,.31,.43,.56,.69]),['base','test'],['full'],9,locked(model(),FORECAST))

