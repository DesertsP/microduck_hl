"""Store and verify small development counterexamples from dev01; no physics or ONNX."""
from pathlib import Path
import gzip, hashlib, json, sys
import numpy as np
E=Path(__file__).resolve().parent/"evidence"
TRACE=E/"dev01-examples.f64.gz"
INDEX=E/"dev01-examples.json"

def assemble():
    records=[]
    samples=[]
    with gzip.open(E/"dev01/stats.jsonl.gz","rt") as f:
        for line in f:
            r=json.loads(line)
            if r["seed"]!=9600004 or r["task"]!="short14" or r["kind"] not in ("wood","mat"):continue
            y=np.load(Path("runs/terrain/dev01/traces")/("{seed}-{task}-{kind}-base-code.npz".format(**r)))["y"]
            assert y.shape==(r["ticks"],96) and hashlib.sha256(y).hexdigest()==r["trajectory"]
            samples.append(y.astype("<f8").tobytes())
            records.append({k:r[k] for k in ("seed","task","kind","ticks","fall","trajectory")})
    assert len(records)==2
    with INDEX.open('x',encoding="utf8",newline="\n") as f:json.dump(records,f,indent=1)
    with TRACE.open('xb') as f:f.write(gzip.compress(b"".join(samples),mtime=0))

def check():
    raw=gzip.decompress(TRACE.read_bytes())
    i=0
    for r in json.loads(INDEX.read_text()):
        n=r["ticks"]*96*8
        assert hashlib.sha256(raw[i:i+n]).hexdigest()==r["trajectory"]
        y=np.frombuffer(raw[i:i+n],dtype="<f8").reshape(-1,96)
        print(r["kind"],len(y),r["fall"],r["trajectory"])
        i+=n
    assert len(raw)==i

if __name__=="__main__":
    if sys.argv[1:]==["--save"]:assemble()
    check()
