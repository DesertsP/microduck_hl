"""Find promising coordinated feedback, then cross-check on disjoint development seeds."""
from .explore import reads,one,knobs,batch,np

def trials():
    names=dict(code=None)
    for ix in range(48):
        r=np.random.default_rng([416,ix])
        def pick(*vs):return float(r.choice(vs))
        names[f"p{ix:02}"]=knobs(threshold=pick(.125,.132,.14),ahead=.07,
            release=pick(.026,.05,.095),lead=pick(0,.045,.08),
            gyro=pick(0,-.03,.015),hip=pick(-.35,0,0,.18),knee=pick(.26,.6,0,0),
            ankle=pick(.3,0,0,-.24),stride=pick(0,.16,.22),
            roll=pick(0,0,.2),lift=pick(-.065,-.035,0),ema=pick(-.25,-.13,0))
    return names

def subset():
    # Any trigger here implies avg>.103 on the unmodified rollout.
    for r in reads("refine01"):
        if r["actor"]=="ema-0.2" and (r["trigger"] or r["fall"]):
            yield one(r)

if __name__=="__main__":
    batch("sweep01",subset(),trials(),11)
