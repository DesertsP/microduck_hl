from .bench import *
def panel(start,n):
    yield from design(start,n)
    for seed in range(start,start+n):
        for a in ('q12','grid','near'):
            for prior,surf,stress in [(False,'wood','base'),(True,'wood','base'),(False,'wood','combo'),(False,'mat','base')]:
                yield (seed,16,prior,stress,surf,a,stress=='combo')
if __name__=='__main__':
    cfg={'stock':[0]*6,'small':[.1,-.06,-.04,.029,.09,9],'medium':[.2,-.1,-.08,.029,.12,16],
         'minimal':[.06,-.04,-.03,.032,.05,8]}
    launch('qdev',panel(9930000,40),cfg,(HERE/'dual.c').read_text(),10,'unified')
