from .mass5 import *
def fixed():
    text=(HERE/'mass6/assist.c').read_text()
    i=text.index('static int assist(')
    a=text[i:].replace('static int assist(', 'static int v4(')
    for j,val in enumerate([0.,1.3,0.,8.,13.,2.]):
        a=a.replace(f'gains[{j}]',str(val))
    return text[:i]+a+(HERE/'stabilize.c').read_text()
def cases():
    p,rows=read('mass6')
    assert p['keys']==nn('nnextra')[0]['keys']
    return [tuple(k) for i,(k,g) in enumerate(rows) if any(v['fall'] for v in g.values()) or i%18==0]
if __name__=='__main__':
    cfg={'stock':[0]*6,'parent':[0,0,0,0,0,-1]}
    for i,v in enumerate([(-.22,.16,.12,-.28),(-.32,.24,.24,-.38),(-.18,.15,0,-.25),
        (-.2,.17,.18,0),(-.12,.18,-.13,-.3),(-.04,0,.23,-.18),(.15,-.12,-.1,.2),(0,0,0,-.32)]):
        for lead,threshold in [(0,10),(1.5,10),(2.5,13)]:
            cfg[f'd{i}-{lead}']=[*v,lead,threshold]
    launch('stop5',cases(),cfg,fixed(),10,'unified')
