"""Separate preparation, rate/response and walk ownership in promising genotypes."""
from .screen import *
def variants():
    mp=json.loads((OUT/'joincheck01/plan.json').read_bytes())['options']
    cfg={}
    for name in ['A13','B11','A15','A5']:
        p=mp[name]
        cfg[name]=p
        cfg[name+'react']=p[:26]+[0.]*13
        cfg[name+'prep']=p[:4]+[0.]*4+p[8:10]+[0.,1.]+[-1]+[0.]*13+p[26:]
        if name.startswith('B'):
            cfg[name+'seat']=p[:12]+[-1]+[0.]*13+p[26:]
    return cfg
if __name__=='__main__':
    run('isolate01',[k for k,g in read('bank03',OUT)if len(k)>7 or g['student']['fall'] or k[0]%6==0],variants(),int(sys.argv[1]),ref='bank03',module='reflex2.c')
