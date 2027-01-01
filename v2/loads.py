"""Expanded, development-only motor and load challenge.
Cross front/back boundaries and asymmetric leg authority without changing
the registered held-out cases or the calibration of the reference model.
"""
from . import bank,trial as t
from itertools import product,chain
import sys
def extra(label,base,size):
    assert label=="weak" and 9646000<=base<9648000 and size<=192
    return chain(product(range(base,base+size),['short14','short20','short30'],
                          ['wood','mat','patch','enter','exit'],['left','right','all','mass']),
                 product(range(base,base+size),['stickL','stickR'],
                         ['wood','mat','enter','exit'],['left','right']))
if __name__=="__main__":
    bank.cache(sys.argv[1],"weak",int(sys.argv[2]),int(sys.argv[3]),int(sys.argv[4]),generate=extra)
