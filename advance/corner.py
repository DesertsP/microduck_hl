"""Development search for matched forward, lateral and yaw progress."""
from .campaign import *
def corner_src():
    src=rapid_src()
    k='static void rapid_d('
    src=src.replace(k,(DIR/'corner.c').read_text(encoding='utf-8-sig')+'\n'+k)
    return src.replace('    feedback_b(x,u,k);','    corner_d(o,s,x,knob_b);\n    feedback_b(x,u,k);')
def enable():
    api.source=opt.source=ship.source=corner_src
def init_corner(tag='rapid63'):
    name,k=trial_cfg(tag)
    k[0]=-4.
    k[28:50]=[.009,-.055,.097,.62,.32,.04,-.015,.17,0.,0.,0.]*2
    return name,k
def corner_ranges():
    bounds=[(.021,-.045,.084),(.023,-.155,.02),(.13,-.39,.43),(.085,.39,.9),
           (.29,-.44,1.6),(.066,-.2,.33),(.041,-.18,.18),(.016,.105,.235),
           (.014,-.045,.045),(.013,-.043,.043),(.068,-.24,.24)]
    return {i+28:x for i,x in enumerate(bounds*2)}
def select(rng,dev,stage,size):
    ids=[i for i,(c,b) in enumerate(dev) if c[1] in ['turnL','turnR']]
    subset=[dev[i] for i in ids]
    return [ids[i] for i in challenge(rng,subset,stage,size)]
def cost(rows,results):
    cost=utility(rows,results)
    z=np.array([[c[6],r['fall'],r['success'],len(set(r['errors'])&{'vx','vy','w'}),r['gain']]
        for (c,b),r in zip(rows,results)])
    calm=z[:,0]<=.34
    cost+=.48*z[calm,1].mean()-.12*z[:,2].mean()-.075*z[calm,2].mean()
    cost+=.027*z[calm,3].mean()+.045*np.abs(np.clip(z[calm,4],0,1)-.62).mean()
    return float(cost)
def train(workers):
    enable()
    search.generate=select
    search.energy=cost
    evolve('corner2',init_corner(),corner_ranges(),48,140,12,workers,732405,'stage/control')
def evaluate_corners(workers):
    enable()
    folder=STORE/'corners';folder.mkdir(exist_ok=True)
    cfg=[trial_cfg('rapid63'),init_corner()]+[get('corner2',i) for i in [7,15,23,31,39,47]]
    cases=[c for c in profile_all() if c[1] in ('turnL','turnR')]
    p=STORE/'qualify/control'
    rows=load(p)
    assert all(tuple(c)==d for (c,r),d in zip(rows,profile_all(),strict=True))
    for k in ['base','execution']:
        info(k,[(c,r['full_'+k]) for c,r in rows if c[1] in ('turnL','turnR')])
    for i,config in enumerate(cfg):
        src=build(config) if i else (STORE/'qualify/rapid63/source.c').read_bytes().decode()
        suite.execute('corners/'+str(i),cases,['test'],['full'],workers,src)
        info(i,[(c,r['full_test']) for c,r in load(folder/str(i))])
def info(k,rows):
    print(k,[[sum(r['fall'] for c,r in rows if c[-1]==j and c[1]==t) for j in [0.]+LEVELS]+
        [sum(r['success'] for c,r in rows if c[1]==t)] for t in ['turnL','turnR']],flush=True)
def profile_all():
    from .qualify import profile
    return profile()
if __name__=='__main__':
    train(3)
    evaluate_corners(3)
