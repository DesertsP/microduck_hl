"""Final unpooled selection comparison. Preserve conventional and high delay checks."""
from .screen import *
from . import screen
def options():
    a,b=[json.loads((OUT/tag/'plan.json').read_bytes())['options'] for tag in ['pick01','pick02']]
    x=b['R6']
    out={'R6':x,'A4t104':a['A4t104'],'B16':a['B16']}
    for name,at,scale in [('soft',88,.70),('later',108,1.),('lateSoft',108,.78),('earlier',73,.88)]:
        p=x.copy()
        p[0]=at
        for j in [28,30,31,32,33,34]:p[j]=round(scale*x[j],7)
        out[name]=p
    return out
def run_trim(n):
    while not (OUT/'qualify_delay/end.json').exists():time.sleep(7)
    keys=list(C.disturbances(14560000,160))+list(design(14565000,64))
    screen.evaluate=D.one
    run('trim01',keys,options(),n,module='reflex3.c')
if __name__=='__main__':run_trim(int(sys.argv[1]))
