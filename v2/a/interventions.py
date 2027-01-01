"""Compact reproducible intervention evidence, without summing reused samples."""
import csv,io
from .runner import *

ACTORS={"a59":"m00","a60":"m00","a64":"a63-c01","a65":"a59-m00",
        "a67":"m00","a68":"m00"}
FIELDS="fall success hard errors first10 tilt slip_mm stop_mm jump power_proxy trajectory".split()
def tables(active=None,filename="interventions.csv"):
    if active is None:active=list(ACTORS.items())
    buf=io.StringIO()
    out=csv.writer(buf,lineterminator="\n")
    out.writerow("batch actor seed task surface stress imu_ms lag_ms first_trigger active_ticks".split()+
                 [prefix+k for prefix in ("q09_","trial_") for k in FIELDS])
    def row(x):
        return ["+".join(x[k]) if isinstance(x[k],list) else x[k] for k in FIELDS]
    for name,n in active:
        root=OUT/name
        assert seal(root)==json.loads((root/'complete.json').read_text())["hash"]
        d=data(name);base=d["code"];v=d[n]
        for c,y in sorted(v.items()):
            z=base[c]
            if y["first_trigger"]<0:assert y["trajectory"]==z["trajectory"]
            if not y["trigger"] and name not in ("a67","a68"):continue
            out.writerow([name,n,*c,z["imu"],z["lag"],y["first_trigger"],y["trigger"]]+row(z)+row(y))
    text=buf.getvalue()
    result=Path(__file__).parent/'evidence'/filename
    if result.exists():assert result.read_text()==text
    else:
        with result.open("x",encoding="utf8",newline="") as f:f.write(text)
    print("rows",len(text.splitlines())-1,"sha256",sha(text.encode()))
if __name__=="__main__":
    if "--guarded" in sys.argv:
        active=[("a74","m00"),("a75","m00"),("a77","m00"),("a76b","direct"),
                ("a76b","r00"),("a80","m00"),("a78","a76b-r00")]
        tables(active,"guarded.csv")
    else:tables()

