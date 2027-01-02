"""Reproduce the late02 diagnostic command. No new test keys."""
from .forensics import *
def late():
    tag='rank01original'
    par=json.load(open(TMP/tag/'plan.json'))['params']['runner2'][0]
    keys=[(k,g) for k,g in read(tag) if any(g[n]['fall'] for n in ('runner2','g25','g20','joint')) and not g['teacher_joint']['fall']]
    opts={n:(par[:55]+k,None) for n,k in [('runner2',[0]*5),('settle',[70,.06,.4,10,0]),
        ('retry',[1,.06,.4,10,1.]),('both',[110,.05,.26,20,1.])]}
    opts.update({f's{a}':(par[:47]+[a]+par[48:],None) for a in [45,65,85,105,125,145,180,200]})
    inspect('late02',0,keys,opts)
if __name__=='__main__':late()
