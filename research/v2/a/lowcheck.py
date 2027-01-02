"""All paired low-speed reviews. Never transfer q09 scores to a candidate."""
from .swingbank import plan
from .verifyset import *

def joined(name,origin,variant,start,n):
    s,k=restore(origin,variant)
    actor=origin+"-"+variant
    tasks=list(plan(start,n))
    run(name,{"code":None,actor:k},tasks,s,initializer=init_panel,
        extra={"from":origin,"variant":variant,"individuals":n,"first":start,"low_speed":True})
    d=data(name);a=d["code"];b=d[actor]
    print(name,actor,len(a),*diff(a,b))
    for tag,filter0 in (("standard",lambda c:c[3]=="base"),("pressure",lambda c:c[3]!="base")):
        part={c:y for c,y in b.items() if filter0(c)}
        old=compare(a,part);mat=compare(a,{c:y for c,y in part.items() if c[2]=="mat"})
        print(tag,len(part),*diff(a,part),"orig falls",old["before"],"mat",mat["before"])

if __name__=="__main__":joined(*sys.argv[1:4],int(sys.argv[4]),int(sys.argv[5]))

