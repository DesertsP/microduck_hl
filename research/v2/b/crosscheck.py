"""Fresh, complete paired verification for a locked development candidate.
Use the on-disk code and knobs, not the latest experimental defaults.
"""
from importlib import import_module
from .screen import run
import sys
def main(label,mod,cohort,workers):
    if not mod.startswith('b') or not mod[1:].isdigit():raise ValueError(mod)
    source=import_module('.'+mod,__package__)
    run(label,source.variants(),source.source(),cohort,int(workers),full=True)
if __name__=='__main__':main(*sys.argv[1:])
