from .bench import *
if __name__=="__main__":
    cfg=json.loads((HERE/"tune/plan.json").read_bytes())["params"]
    names=["stock","r0_0.058","r0_0.063","r1_0.073","r2_0.063","r3_0.073","r5_0.063"]
    launch("cross",design(9911000,80),{k:cfg[k] for k in names},(HERE/"pulse.c").read_text(),12)
