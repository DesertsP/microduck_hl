"""A09: onset before rapid backward pitch reversal, diagnostic teacher only."""
from .collect import *
from . import action,teacher
def source():
    c=teacher.source()
    return c[:c.index('    double omega=',c.index('API int adaptive'))]+(policy.DIR/'route.c').read_text()+c[c.index('    double answer[14];',c.index('API int adaptive')):]
def variants():
    return {f'z{i:02}':[1.,-.3,1.,lim,lim,.18,400,pos,.23,.90,0.,1.]
       for i,(pos,lim) in enumerate(itertools.product((.09,.105,.12),(.12,.18,.24)))}
if __name__=="__main__":
    name,group=sys.argv[1:3]
    cases=action.subset(group,1.,.09)
    print("Subset",len(cases),flush=True)
    run(name,variants(),cases,source(),save=True,initializer=setup,runner=store_probe)
    summarize(name,None if group=='train' else group)

