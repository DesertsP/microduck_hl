"""Full prospective development check, with no cue-based preselection.
Use only an immutable controller snapshot and balanced fresh virtual machines.
"""
from .verifyset import *
import itertools

def cohort(start,n):
    # Exactly 28 individuals cover all family x additional stress pairs.
    extra=("all","zero","left","right","mass","combo","bus")
    kinds=("wood","mat","enter","exit","patch")
    assert n%28==0 and start%4==0
    yield from full(start,n)
    for s in range(start,start+n):
        stress=extra[((s-start)//4)%len(extra)]
        for task,kind in itertools.product(("short14","short20","short30","turnL","turnR"),kinds):
            yield s,task,kind,stress
        for task,kind in itertools.product(("stickL","stickR"),("wood","mat","enter","exit")):
            yield s,task,kind,stress
        if s<start+4:
            yield s,"cycle","wood","base"
            for task,kind in itertools.product(("long16","long20"),("wood","mat","enter","exit")):
                yield s,task,kind,"base"

def joined(batch,origin,variant,start,count):
    src,config=restore(origin,variant)
    actor=origin+"-"+variant
    cases=list(cohort(start,count))
    run(batch,{"code":None,actor:config},cases,src,initializer=init_panel,
        extra={"from":origin,"variant":variant,"individuals":count,"first":start})
    d=data(batch);a=d["code"];b=d[actor]
    print(batch,origin,variant,len(a),*diff(a,b))
    for name,pred in (("standard",lambda k:k[3]=='base' and k[1].startswith(('short','turn'))),
                      ("pressure",lambda k:k[3]!='base' and k[1].startswith(('short','turn'))),
                      ("series",lambda k:k[1].startswith(('stick','long','cycle')))):
        part={k:r for k,r in b.items() if pred(k)}
        q=compare(a,part)
        mat=compare(a,{k:r for k,r in part.items() if k[2]=='mat'})
        print(name,len(part),*diff(a,part),'orig falls',q['before'],'mat',mat['before'])
if __name__=="__main__":
    joined(*sys.argv[1:4],int(sys.argv[4]),int(sys.argv[5]))

