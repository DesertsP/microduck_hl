"""Independent transfer of ranks to fresh development designs, not holdout."""
from .screen import *
def ranked(tag,gens):
    out={}
    for j in gens:
        ranks=json.load(open(OUT/tag/f'rank{j:02}.json'))
        for branch in 'AB':
            v=next(r[3] for r in ranks if (r[3][12]<0)==(branch=='A'))
            if v not in out.values():out[f'{branch}{j}']=v
    return out
def early(n):
    v=ranked('reflex01',[5,9,11])
    run('refcheck01',[k for k,g in read('bank02',OUT)],v,n,ref='bank02',module='reflex.c')
def fresh(tag,n,count):
    keys=list(C.disturbances(14130000,count))+list(design(14131000,count))
    run(tag,keys,{},n)
if __name__=='__main__':
    if sys.argv[1]=='early':early(int(sys.argv[2]))
    else:fresh(sys.argv[1],int(sys.argv[2]),int(sys.argv[3]))
