"""Historical consistency only. Never used to measure generalization."""
from .unify import *
from rr.controller import HERE as RR
def verify():
    lab=host.Harness(*compose())
    n=0
    with gzip.open(RR/"evidence/holdout/pairs.jsonl.gz") as f:
        for case,(a,b) in map(json.loads,f):
            if case[0]=="rise" or not b['success'] or a['success']:continue
            row,_=lab.run(tuple(case),"candidate")
            require(row["trajectory"]==b["trajectory"] and lab.back.sim.state[3734]>0,str(case))
            n+=1
    require(n==29,"missing historical gains")
    print("RR01 gains reproduced exactly",n)
if __name__=="__main__": verify()
