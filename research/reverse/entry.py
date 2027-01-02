"""B02 independent development, no selection on B01 holdout."""
import gzip,json,hashlib,ctypes as ct,subprocess,itertools,time,multiprocessing as mp
from . import run
from .lab import PKG,ROOT,compile_text
from pathlib import Path

NAMES=("code","cap","fade")

def source(a):
    return ((PKG/"controller.c").read_text(encoding="utf8")+
            f"\n#define ENTRY_MODE {NAMES.index(a)}\n"+(ROOT/"entry.c").read_text(encoding="utf8"))

def init():
    run.init(["code"])
    run.actors=NAMES
    for a in NAMES[1:]:
        library=ct.CDLL(str(compile_text("entry_"+a,source(a))))
        run.libs.append(library)
        run.lab.policies[a]=library.entry

def main():
    jobs=[]
    for seed in range(9903000,9903016):
        for k in ("wood","mat"):
            for task in (21,25,30,34,36,41,160,"push","jitter","returnLight"):
                jobs.append((seed,task,k,"base"))
    for seed in range(9903016,9903024):
        for task in (21,34,36,"jitter","returnLight"):
            jobs.append((seed,task,"wood","combo"))
    dst=Path("runs/reverse/entry")
    dst.mkdir(parents=True,exist_ok=False)
    start=time.time()
    design=dict(batch="entry",head=subprocess.check_output(["git","rev-parse","HEAD"],text=True).strip(),
        actors=NAMES,cases=jobs,start=start,compiled={a:hashlib.sha256(source(a).encode()).hexdigest() for a in NAMES[1:]},
        sources={p.as_posix():hashlib.sha256(p.read_bytes()).hexdigest() for p in map(Path,["reverse/run.py","reverse/entry.py","reverse/entry.c","terrain/bench.py","terrain/contact.py","policies/night01_main/controller.c","policies/night01_main/constants.bin"])})
    (dst/"design.json").write_text(json.dumps(design,separators=(',',':'))+"\n",encoding="ascii")
    out=dst/"stats.jsonl.gz"
    with gzip.open(out,"xt",encoding="ascii",newline="\n") as f:
        with mp.get_context("spawn").Pool(3,init) as pool:
            for j,rows in enumerate(pool.imap(run.job,jobs,chunksize=2)):
                for row in rows:f.write(json.dumps(row,separators=(',',':'),allow_nan=False)+"\n")
                if j%100==0:print(j,len(jobs),flush=True)
    end=dict(n=len(jobs)*len(NAMES),elapsed=time.time()-start,gzip=hashlib.sha256(out.read_bytes()).hexdigest())
    (dst/"complete.json").write_text(json.dumps(end)+"\n",encoding="ascii")
    print(end)
if __name__=="__main__":main()
