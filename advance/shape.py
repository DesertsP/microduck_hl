from .evaluate import *
import advance.search as opt
import advance.delivery as ship
def modified(src):
    marker='API int candidate('
    src=src.replace(marker,(DIR/'shape.c').read_text(encoding='utf-8-sig')+'\n'+marker)
    src=src.replace('    feedback_b(x,u,k);','    if(k[47])course_d(o,s,x,k,risk);\n    feedback_b(x,u,k);')
    src=src.replace('        u[j]=a[0]?alpha','        if(k[47])alpha+=k[48]*(1.-b);\n        u[j]=a[0]?alpha')
    return src.replace('    a[0]+=1.;\n    return APPLIED;\n}', '    a[0]+=1.;\n    return APPLIED;\n}',0).replace('gait_c(s,o,u,k,risk);','gait_c(s,o,u,k,risk);\n    if(k[47])shape_d(s,o,u,k,risk);')
def shaped():
    return modified(source())
def enable():
    api.source=opt.source=ship.source=shaped
def make(cfg,delta=0.,margin=.045,rate=0.,high=0.,aw=0.,yaw=0.,damping=0.,lateral=0.,back=0.):
    name,k=cfg[0],cfg[1].copy()
    k[47:57]=[1.,delta,margin,rate,high,aw,yaw,damping,lateral,back]
    return name,k
TUNE={48:(.044,-.26,.015),49:(.016,.01,.11),50:(.16,.15,1.1),51:(.18,0.,1.),52:(.2,0.,1.),
      53:(.34,0.,2.8),54:(.08,-.15,.6),55:(.04,-.10,.21),56:(.035,-.08,.16)}
def sweep():
    cfg=get('move2',40)
    return [cfg,make(cfg,-.14),make(cfg,yaw=1.7,damping=.18),make(cfg,rate=.96,high=.97),
            make(cfg,rate=.92,high=.5,aw=.3,yaw=1.6,damping=.2),make(cfg,-.08,.06,.98,.8,.15,1.7,.15,.08,.06)]
if __name__=='__main__':
    enable()
    race('shape',sweep(),[0.,.14,.34,.54,.84,1.2],5)
    evolve('tracking',sweep()[-1],TUNE|contract(WALK,.5)|contract({i:DEFAULT[i] for i in [6,7,8,9,21,22,23,24,25,26,27,28,29]},.36),46,140,14,5,1101,'wide')
    race('trackingcheck',[get('tracking',i) for i in (6,14,23,31,39,45)],[0.]+LEVELS,5)

