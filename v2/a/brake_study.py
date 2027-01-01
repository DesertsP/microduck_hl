"""Isolate braking and steering correction with the same local C gains."""
from .balanced import *
def brake():
    return {f'r{i:02}':[1.,.035,1.,lim,lim,.18,400,post,.12,.72,.6,.13]
            for i,(post,lim) in enumerate(itertools.product(
                (.095,.1,.105,.11,.115),(.12,.15,.18,.22)))}
def drive():
    return {f'c{i:02}':[th,.04,1.,lim,lim,.18,400,1.,.118,.72,heading,.13]
            for i,(th,lim,heading) in enumerate(itertools.product(
                (.095,.10,.105,.11),(.135,.17,.205),(.36,.75)))}
def params(m):
    if m=='drive':return drive()
    if m=='brake':return brake()
    raise ValueError(m)

if __name__=="__main__":
    name,group,mode=sys.argv[1:4]
    cases=action.subset(group,.095,1.) if mode=='drive' else action.subset(group,1.,.095)
    data=pack(OUT/"a10"/"balance1.npz")
    run(name,params(mode),cases,source(data,"guard.c"),extra={'data_sha':sha(data)})
    summarize(name,None if group=="train" else group)
