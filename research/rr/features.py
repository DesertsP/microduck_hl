from rr.probe import *
from concurrent.futures import ProcessPoolExecutor
def init():
 global h
 h=Harness(q09_monitor(),[0]*12)
def run(item):
 c,a=item
 r,y=h.run(c,"code")
 assert r["trajectory"]==a["trajectory"]
 return y[50:170,16:50]
if __name__=="__main__":
 items=[(c,a) for batch in ("pre63_regress","broad64_regress","shadow_full02") for c,a in data(batch) if c[2] in (21,25,30,34,"returnLight")]
 with ProcessPoolExecutor(4,initializer=init) as pool:
  records=list(pool.map(run,items,chunksize=6))
 np.savez("runs/signals.npz",obs=np.stack(records),items=json.dumps(items))
