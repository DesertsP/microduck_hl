"""Correct the pilot's padded stop task without changing physics or its raw rows."""
from .suite import *
def repair(name):
    rows=read(name)
    agents=list(rows[0][1])
    cases=[c for c,_ in rows if c[1]=='stop']
    actors=list(dict.fromkeys(a.split('_')[1] for a in agents))
    modes=list(dict.fromkeys(a.split('_')[0] for a in agents))
    dest=name+'_deadline'
    execute(dest,cases,actors,modes,7)
    corrected=read(dest)
    old={tuple(c):z for c,z in rows if c[1]=='stop'}
    for c,z in corrected:
        for a,y in z.items():
            assert y['hash']==old[tuple(c)][a]['hash']
    print('identical physics',len(cases)*len(agents))
if __name__=='__main__':
    repair('pilot')
    repair('teacher')

