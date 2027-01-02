"""Pre-lock supplementary selection, different seeds from all seven final panels."""
from .screen import *
from . import screen
def nominate():
    ranks=[]
    for tag in ['pick01','pick02']:
        cfg=json.loads((OUT/tag/'plan.json').read_bytes())['options']
        rows=read(tag,OUT)
        for n,x in cfg.items():
            f=sum(g[n]['fall'] for k,g in rows)
            wood=sum(g[n]['fall']and not g['student']['fall']for k,g in rows if k[4]=='wood')
            new=sum(g[n]['fall']and not g['student']['fall']for k,g in rows)
            reg=sum(g[n]['fall']for k,g in rows if len(k)==7 and k[3]=='base'and k[5]!='grid')
            ranks.append((f+.2*new+.5*wood+reg,f,n,x))
    ranked=sorted(ranks)
    out={a[2]:a[3] for a in ranked[:4]}
    for route in [False,True]:
        a=next(a for a in ranked if (a[3][12]>=0)==route)
        out[a[2]]=a[3]
    return out
def init(opt,profile,module):
    install(opt,'original' if profile=='high'else profile,module)
    if profile=='high':
        sim=A.obj.seat.sim;old=sim.reset
        def reset(*args,**kw):
            c=old(*args,**kw)
            c.lag,c.imu_lag=6,1
            return c
        sim.reset=reset
def check(item):
    k,g=D.one(item)
    if k[0]>=14540000:assert g['student']['lag']==30 and g['student']['imu']==20
    return k,g
def run_all(n):
    while not all((OUT/tag/'end.json').exists()for tag in ['pick01','pick02']):time.sleep(6)
    cfg=nominate()
    screen.install=init
    screen.evaluate=check
    run('qualify_fir',list(design(14530000,96)),cfg,n,profile='fir',module='reflex3.c')
    grid=[(i,w,h,'base','wood',0,False) for i in range(14540000,14540256)for w in [16,109]for h in [False,True]]
    run('qualify_delay',grid,cfg,n,profile='high',module='reflex3.c')
if __name__=='__main__':run_all(int(sys.argv[1]))
