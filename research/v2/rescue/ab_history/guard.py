"""Construct research-only causal variants from the archived development C sources.
No physics, model, evaluation logs, time index or case identifier is needed.
"""
import gzip
import hashlib
import json
from pathlib import Path

B = Path(__file__).resolve().parents[2] / "b" / "evidence"
Q09 = "4cc819712985a3ea84643a7994125f91cbec22a689bbee071594f30eab151cf0"
PARENTS = {
    "G33": ("n33", "h0.025", "ab92b14c75b041bc693c351f531d4cf20d4e5a1f0583976098799c1575244e0f",
            [0.32, 0.5, 0.027, 0.78, 0.71, 0.82, 0.025, 13, 0.41, 0.22, 0.44, 0.124]),
    "G37": ("n37", "g0.85_0.044", "794b3c5790c37d184dc6aac1ed0a218ec6f06002ea857cfcc8dc9ca6578d0b80",
            [0.32, 0.107, 0.012, 0.78, 0.71, 0.82, 0.044, 0.85, 0.41, 0.22, 0.44, 0.124]),
}


def sha(data):
    return hashlib.sha256(data).hexdigest()


def replace(src, before, after):
    if src.count(before) != 1:
        raise ValueError("unexpected control block")
    return src.replace(before, after)


def build(name):
    tag, actor, digest, expected = PARENTS[name]
    design = json.loads((B / tag / "design.json").read_bytes())
    knobs = design["variants"][actor]
    raw = gzip.decompress((B / "programs" / (digest[:16] + ".c.gz")).read_bytes())
    if not (sha(raw) == design["source"] == digest and knobs == expected and sha(raw[:42258]) == Q09):
        raise ValueError("parent hash, gains or q09 prefix mismatch")
    src = raw.decode("utf-8")
    if name == "G33":
        if "a[106]" in src:
            raise ValueError("occupied turn history")
        at = "    a[33]=forward?a[33]+1.:(idle?a[33]:0.);"
        src = replace(src, at, """    /* G33: inherit B37's decaying turn history. Retain the last
       moving estimate through the existing eligible settling interval. */
    if(forward)a[106]=fabs(o[50])>.7?1.:a[106]*.8;
    else if(!idle || a[34]>90.)a[106]=0.;
""" + at)
        at = "    return o[3]>.038 && risk>k[10];"
        src = replace(src, at, """    /* During a turn stop do not start or extend a second correction.
       The underlying q09 brake and an existing transfer remain intact. */
    if(a[106]>.5)return 0;
""" + at)
    else:
        if "a[109]" in src:
            raise ValueError("occupied admission memory")
        # B43 uses fixed speed norm 2 rad/s and nominal sole height gap 3.6 mm.
        # B37 needs its own k[0] and k[2] for the unmodified moving branch.
        src = replace(src, """    if(a[106]<.5)return 0;
    return o[3]>.038 && risk>k[10];""", """    /* G37: first turn-stop cue must still admit foot transfer. */
    if(a[106]<.5 || o[3]<=.038 || risk<=k[10])return 0;
    double speed2=0.;
    for(int j=0;j<14;j++)if(j<5 || j>=9)speed2+=o[20+j]*o[20+j];
    FootB l=foot_b(o,0),r=foot_b(o,1);
    return speed2>=4. && fabs(l.down-r.down)>=3.6?1:-1;""")
        src = replace(src, "    return fire_b(o,assess_b(o,a),kb,a);", """    double risk=assess_b(o,a);
    if(!a[35] || o[48]>.05)a[109]=0.;
    if(a[109]<0. || risk==-99.)return 0;
    int event=fire_b(o,risk,kb,a);
    if(o[48]>.05 || !event)return event;
    if(!a[109])a[109]=event;
    return a[109]>0.;""")
        # Each grid column represents a different first-write decision.
        src = replace(src, """        if(risk==-99.)continue;
        for(int j=0;j<n;j++){
            if(when[j]<0 && fire_b(o+51*t,risk,k+12*j,a))when[j]=t;
        }
    }
}""", """        if(!a[35] || o[51*t+48]>.05)
            for(int j=0;j<n;j++)if(when[j]==-2)when[j]=-1;
        if(risk==-99.)continue;
        for(int j=0;j<n;j++)if(when[j]==-1){
            int event=fire_b(o+51*t,risk,k+12*j,a);
            if(event)when[j]=event>0?t:-2;
        }
    }
    for(int j=0;j<n;j++)if(when[j]==-2)when[j]=-1;
}""")
    if not src.startswith(raw[:42258].decode("utf-8")):
        raise ValueError("modified q09 prefix")
    return src, knobs


if __name__ == "__main__":
    for variant in PARENTS:
        source, params = build(variant)
        print(variant, sha(source.encode()), params)
