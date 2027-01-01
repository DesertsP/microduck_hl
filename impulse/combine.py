from .stride import *
def variants():
    ref=dict(sag=1.,other=1.,head=1.)
    gait=dict(reach=.025,cross=.045,flex=-.03,pitch=.045,roll=-.045)
    common=dict(**ref,**gait,slow=.45,extra=1.)
    return [gains(),gains(**ref),gains(**ref,slow=.45,extra=1.),gains(**common),
        gains(**common,trim=.25,vote=3.),gains(**common,trim=.5,vote=2.),
        gains(**common,trim=.8,vote=1.),gains(**ref,extra=1.,roll=-.05,slow=.25,pitch=.035),
        gains(sag=1.4,other=1.4,head=1.4,**gait,slow=.4,extra=1.,trim=.25,vote=3.)]
def evaluation():
    opts=variants()
    data=read('develop')
    r=np.random.default_rng(975)
    candidates=[(c,z['full_base'],c[3]-1) for c,z in data if c[-1] and c[1]!='stand' and z['full_base']['fall'] and c[3]<z['full_base']['at']<c[3]+60]
    chosen=[candidates[i] for i in r.permutation(len(candidates))[:2350]]
    run('combinations',strategy(),chosen,opts,opts[0],135,9)
    cfg,a=load_run('combinations')
    print('safe',(a[:,:,0]==0).sum(0),'slides',(a[:,:,3]>.05).sum(0),'stable',((a[:,:,12]>.99)&(a[:,:,0]==0)).sum(0))
if __name__=='__main__':evaluation()

