"""Run a single-process study with the exact same replay and rollout logic.
This isolates Windows child creation from controller behavior. Do not change
the scorer, physics, timing or cache. Use a fresh output directory per batch.
"""
from contextlib import contextmanager
from . import screen,pressure
import importlib,sys
class Serial:
    @contextmanager
    def Pool(self,workers,initialize,args):
        if workers!=1:raise ValueError('single-process only')
        initialize(*args)
        yield self
    def imap_unordered(self,job,items,chunksize=1):return map(job,items)
    def get_context(self,which):return self

def main(name,model,base):
    mod=importlib.import_module('.'+model,__package__)
    screen.mp=Serial()
    pressure.mp=Serial()
    if base.startswith('bank_'):
        pressure.run_bank(name,base,mod.source(),mod.variants(),1,False)
    else:
        screen.run(name,mod.variants(),mod.source(),base,1,False)
if __name__=='__main__':main(*sys.argv[1:])
