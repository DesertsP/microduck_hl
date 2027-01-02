"""Run pinned independent variants sharing a single C program within
one process. A single screening pass; separate re-simulation for every
trigger and every refusal on the extended panels.
"""
from .suite import *
from .serial import Serial,pressure
def run(num,ids,wait_for,first,last):
    while not all((screen.OUT/name/'complete.json').is_file() for name in wait_for.split(',')):
        time.sleep(1)
    screen.mp=Serial();pressure.mp=Serial()
    cfg={}
    source=None
    for i in range(int(first),int(last)+1):
        mod=import_module('.b'+str(i),__package__)
        if source is None:source=mod.source()
        assert source==mod.source()
        cfg.update(mod.variants())
    for g in ids:
        for tag in groups[int(g)]:
            alias=aliases.get(tag,'b'+tag+'_cache')
            if alias.startswith('bank_'):
                pressure.run_bank(tag+num,alias,source,cfg,1,False)
            else:
                screen.run(tag+num,cfg,source,alias,1,False)
if __name__=='__main__':run(*sys.argv[1:])
