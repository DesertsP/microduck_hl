"""GA: causal first-admission check for the development A05/l15 controller."""
import hashlib
import json
from pathlib import Path

PARENT = Path(__file__).resolve().parents[2] / "evidence" / "F03"
SOURCE = "e6c869342eddd2f2f2b15c4ea1411916c07e51aeaaddd08d336e21c4d9ecfb04"
Q09 = "4cc819712985a3ea84643a7994125f91cbec22a689bbee071594f30eab151cf0"
GAINS = [0.1, 0.07, 1.0, 0.18, 0.18, 0.25, 500, 0, 1, 0.9, 0, 0]

GATE = """    /* GA. The historical forecast can stay negative into a rebound.
       Admit a new transfer only on a confirmed, still growing backward lean.
       Use gravity and gyro measurements, not a contact or a clock. */
    double radius2=o[3]*o[3]+o[4]*o[4];
    a[29]=fmax(radius2,.996*a[29]);
    double slope=o[3]-a[31];
    a[31]+=.30*slope;
    a[30]+=.35*(clip1(omega,3.)-a[30]);
    if(a[32]>0.){
        int calm=radius2<.07*.07 && fabs(omega)<.65 && fabs(z/6.)<.07;
        a[32]=calm?a[32]-1.:8.;
    }
    if(danger && a[0]<=0.){
        int growing=o[3]<-.04 && slope<-.004 && omega<-.06 && a[30]<-.04;
        int confirmed=a[22]<=-k[0] && a[29]<.16*.16;
        if(!growing || !confirmed || a[32]>0.){
            danger=0;
            a[32]=8.;
        }
    }
    if(danger)a[28]=k[6]+1.;"""


def build(name):
    if name != "GA":
        raise ValueError(name)
    raw = (PARENT / "source.c").read_bytes()
    design = json.loads((PARENT / "design.json").read_bytes())
    knobs = design["variants"]["l15"]
    if not (hashlib.sha256(raw).hexdigest() == design["controller"] == SOURCE
            and hashlib.sha256(raw[:42258]).hexdigest() == Q09 and knobs == GAINS):
        raise ValueError("unexpected A05 source, q09 prefix or parameters")
    old = "    if(danger)a[28]=k[6]+1.;"
    src = raw.decode("utf-8")
    body = src[src.index("API int adaptive("):]
    if body.count(old) != 1 or any(f"a[{i}]" in body for i in range(29, 33)):
        raise ValueError("unexpected A gate or occupied state")
    return src.replace(old, GATE, 1), knobs


if __name__ == "__main__":
    source, params = build("GA")
    print("GA", hashlib.sha256(source.encode()).hexdigest(), params)
