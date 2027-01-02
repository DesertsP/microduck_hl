from .shape import *
def mirrored():
    s=shaped()
    marker='API int candidate('
    s=s.replace(marker,(DIR/'mirror.c').read_text(encoding='utf-8-sig')+'\n'+marker)
    return s.replace('    feedback_b(x,u,k);','    feedback_b(x,u,k);\n    if(k[57])mirror_d(o,x,u,k);')
def use():
    api.source=opt.source=ship.source=mirrored
def variant(cfg,fraction=.4,threshold=.10,stance=.0,sign=.0):
    m,k=cfg[0],cfg[1].copy()
    k[57:61]=[fraction,threshold,stance,sign]
    return m,k
def cases(start=91070000):
    # Paired directions and commands on each identity. One pulse type.
    out=[]
    for c in grid(start,648,[0.,.24,.34,.44,.68,1.]):
        seed,task,floor,on,d,w,j=c
        if task in ('stand','stop'):continue
        d=5+seed%3
        t={'turnL':'turnR','turnR':'turnL','sideL':'sideR','sideR':'sideL'}.get(task,task)
        out.append((seed,task,floor,on,d,'hit',j))
        out.append((seed,t,floor,on,8-d,'hit',j))
    return out
def probes(cfg):
    return [cfg,variant(cfg,.22,.1),variant(cfg,.52,.105),variant(cfg,.85,.09),variant(cfg,.5,.075,.5),variant(cfg,.5,.075,-.5),
            variant(cfg,.5,.09,0.,.5),variant(cfg,.5,.09,0.,-.5)]
def run(name,cfg,workers=5):
    use()
    if not (STORE/'mirrored/end.json').exists():
        suite.execute('mirrored',cases(),['base','execution','test'],['full'],workers,restore())
    race(name,probes(cfg),(.24,.34,.44,.68,1.),workers,bench='mirrored')
if __name__=='__main__':run('mirror1',get('move2',40),4)

