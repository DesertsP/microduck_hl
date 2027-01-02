"""Paired gain ablations. Scoring includes failures in pre-walk."""
from .arena import *
def arm(w=.002,down=0.,up=0.,late=0.,r=1.,g=1.,cap=.6,fade=300.):
    return ([r,g,down,up,late,cap,fade],TMP/'train02'/f'schedule{w}.npy')
if __name__=='__main__':
    arms={}
    for w in [.0002,.02]:
        for f in [.08,.20,.4,.7]:
            for label,a in [('D',[f,0.,0.]),('R',[0.,f,0.]),('E',[0.,0.,f]),('A',[f,f,f])]:
                arms[f'{label}{w}_{f}']=arm(w,*a)
    launch('mix01',design(12101200,48),arms,(HERE/'schedule.c').read_text(),workers=10)
