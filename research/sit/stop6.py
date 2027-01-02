from .stop5 import *
if __name__=='__main__':
    cfg={'stock':[0]*6,'parent':[0,0,0,0,0,-1]}
    for i,v in enumerate([(-.04,0,.23,-.18),(-.04,0,.23,0),(0,0,.32,-.08),(.08,-.06,.18,-.1)]):
        for lead,threshold in [(1.5,10),(2,7),(1,14)]:
            cfg[f'f{i}-{lead}']=[*v,lead,threshold]
    keys=keys_for('nndev')+keys_for('nnconfirm')
    meta=json.loads((HERE/'guarded.json').read_bytes())
    launch('stop6',[k for i,k in enumerate(keys) if meta[i][1]['parent'][0] or meta[i][1]['teacher'][0] or i%17==0],cfg,fixed(),10,'unified')
