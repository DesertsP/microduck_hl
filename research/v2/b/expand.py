"""Generate supplemental, uncensored development baselines for route B."""
from .probe import OUT,key,name
from .prepare import prepare
from terrain.bench import Bench
import argparse, multiprocessing as mp, numpy as np,json,time,hashlib
from pathlib import Path
from itertools import product

def init(path):
    global b,d
    b=Bench(adaptive=False)
    d=path/'traces'
def job(case):
    row,z,_=b.run(*case,trace=True)
    np.savez(d/(name(row)+'-code.npz'),y=z)
    return row

def main():
    p=argparse.ArgumentParser()
    p.add_argument("label")
    p.add_argument("start",type=int)
    p.add_argument("n",type=int)
    p.add_argument("--workers",type=int,default=4)
    p.add_argument("--kinds",nargs='+',default=['wood','mat','enter','exit','split','splitR','patch'])
    p.add_argument("--tasks",nargs='+',default=['short14','short20','short30','turnL','turnR'])
    p.add_argument("--stress",nargs='+',default=['base'])
    a=p.parse_args()
    assert 9630000<=a.start<a.start+a.n<=9640000 and 1<=a.workers<=5
    path=OUT/a.label
    (path/'traces').mkdir(parents=True,exist_ok=False)
    start=time.time()
    design=dict(opts=vars(a),source=hashlib.sha256(Path(__file__).read_bytes()).hexdigest(),start=start)
    (path/'design.json').write_text(json.dumps(design,indent=1))
    cases=list(product(range(a.start,a.start+a.n),a.tasks,a.kinds,a.stress))
    n=0;fall=0;passed=0
    with (path/'stats.jsonl').open('x') as f,mp.get_context("spawn").Pool(a.workers,init,(path,)) as pool:
        for row in pool.imap(job,cases,chunksize=5):
            f.write(json.dumps(row,separators=(',',':'),allow_nan=False)+'\n')
            n+=1;fall+=row['fall'];passed+=row['success']
    result=dict(seconds=time.time()-start,n=n,fall=fall,passed=passed,sha256=hashlib.sha256((path/'stats.jsonl').read_bytes()).hexdigest())
    (path/'complete.json').write_text(json.dumps(result,indent=1))
    print(result,flush=True)
    prepare(OUT/(a.label+'_cache'),path)
if __name__=='__main__':main()
