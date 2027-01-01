"""Additional development regressions. Includes previously failed cases,
not a representative estimate and never a new holdout."""
from . import trial as t,check
from .witness import test
import sys,json

def main(tag,actors):
    cases={}
    for ext,label in [(False,'short'),(True,'extras')]:
        p=t.ROOT/'v2/evidence'/('witness36_U08M_'+label)
        d,g,_=check.read(p)
        check.require(d['stage']=='development' and d['extended']==ext,'development only')
        cases[ext]=set(g)
    cases[False].update({(9626950,'short14','splitR','base'),(9627446,'short14','mat','base')})
    cases[True].add((9667043,'long16','enter','base'))
    for actor in actors:test(t.OUT/'proposals'/actor,tag,cases,1,'v2.sentinel')
if __name__=='__main__':main(sys.argv[1],sys.argv[2:])
