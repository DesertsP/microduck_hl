"""Post-hoc diagnostic only. Replay wood fall pairs without changing parameters."""
import argparse,gzip,hashlib,json
import numpy as np
from .review import ROOT,load
from . import run

def main():
    p=argparse.ArgumentParser()
    p.add_argument("--save",action="store_true")
    args=p.parse_args()
    data=load("test")
    keys=[k for k in data["code"] if k[2]=="wood" and any(v[k]["fall"] for v in data.values())]
    run.init(list(data))
    execute=run.lab.sim.run
    history=[]
    def capture(*a,**kw):
        y=execute(*a,**kw)
        history.append(y.copy())
        return y
    run.lab.sim.run=capture
    traces=[]
    idx=[]
    for key in keys:
        for actor in data:
            ref=data[actor][key]
            row=run.rollout(*key,actor)
            y=history.pop()
            assert row==ref
            assert hashlib.sha256(y).hexdigest()==ref["trajectory"]
            i=ref["start"]
            tilt,yaw=run.angles(y)
            pitch=np.rad2deg(np.arcsin(np.clip(2*(y[:,3]*y[:,5]-y[:,6]*y[:,4]),-1.,1.)))
            n=ref["first10"]
            info=dict(case=key,actor=actor,frames=len(y),trajectory=ref["trajectory"],
                tilt10=n,pitch_at_10_deg=None if n is None else float(pitch[n]),
                switch_s=ref["first_switch_s"],switch2_s=ref["second_switch_s"],
                side=ref["first_side"],swaps=ref["swaps"],fall=ref["fall"],
                x_at_1s_mm=float((y[i+49,0]-y[i-1,0])*1000.) if len(y)>i+49 else None)
            traces.append(y.astype("<f8").tobytes())
            idx.append(info)
    array=b"".join(traces)
    record={"shape":"concatenated rows of 96 little-endian float64 in engine.c order",
            "sha256":hashlib.sha256(array).hexdigest(),"pairs":idx}
    f=ROOT/"fall_pairs.f64.gz"
    j=ROOT/"fall_pairs.json"
    if args.save:
        with f.open("xb") as out:out.write(gzip.compress(array,mtime=0))
        with j.open("x",encoding="ascii") as out:json.dump(record,out,indent=1)
    else:
        assert json.loads(j.read_text())==json.loads(json.dumps(record))
        assert gzip.decompress(f.read_bytes())==array
    print(len(keys),"paired failures. All trajectory hashes match.")

if __name__=="__main__":main()
