"""Rehearse the analysis on small development data before the freeze."""
from .seal import selected
from .finalsuite import *
from .results import output,viewer,save
def rehearse(label):
    src=selected()
    jobs=grid(8290000,108,[.31,.43,.65])
    execute(label,jobs,['base','test'],['full','walk'],8,src)
    execute(label+'_rl',jobs,['execution'],['full'],8)
    execute(label+'_q09',jobs,['code'],['full'],8)
    batch(label+'_task',src,tasks(8291000,54),7)
    verify(label+'_fault',label+'_task',src,7)
    review(label);output(label)
    save(label,src);viewer(label)
if __name__=='__main__':rehearse('dry')

