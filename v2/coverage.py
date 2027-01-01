"""Keep the actuator and recovery law fixed. Expand only the evidence for
reliable early interventions, using simultaneous margins on forecast
growth, body rates and observed support response. The first variant is a reproducibility control.
"""
from . import confident,legacy,quick
import sys

def grid():
    out={'control':confident.grid()['c070']}
    # (risk, rate cap, recent support upper bound, growth, tail, support floor)
    settings=[
      (.110,1.60,1.12,.002,-.01,.76),(.110,1.65,1.10,.001,-.015,.74),
      (.110,1.75,1.13,.004,-.012,.71),(.110,1.80,1.10,.001,-.015,.78),
      (.110,1.48,1.12,.004,-.008,.74),(.110,1.77,1.09,.006,-.018,.66),
      (.108,1.56,1.13,.006,-.012,.75),(.108,1.73,1.13,.006,-.005,.69),
      (.108,1.56,1.09,.002,-.009,.78),(.106,1.65,1.10,.009,-.008,.76),
      (.106,1.54,1.11,.006,-.003,.79),(.106,1.56,1.11,.006,-.012,.74),
      (.106,1.64,1.10,.003,-.011,.80),(.105,1.72,1.13,.005,-.009,.75),
      (.104,1.58,1.10,.008,-.008,.78),(.103,1.64,1.11,.006,-.010,.72),
      (.102,1.57,1.11,.009,-.005,.78),(.102,1.68,1.13,.012,-.002,.72),
      (.111,1.55,1.14,.004,-.012,.73),(.112,1.72,1.14,.009,-.016,.74),
      (.112,1.70,1.11,.005,-.012,.66),(.113,1.74,1.16,.003,-.011,.78),
      (.109,1.63,1.14,.001,-.007,.76),(.109,1.68,1.10,.004,-.014,.68)
    ]
    for j,(r,cap,hi,first,last,lo) in enumerate(settings):
        out[f'g{j:02d}']=[r,-lo,-.68,hi,.75,.117,155,18,.25,cap,first,last]
    return out
def summary(name):
    from .trial import OUT
    import json
    report=json.loads((OUT/name/'complete.json').read_bytes())['changes']
    keep=[]
    for actor,g in report.items():
        v=g.get("all",{})
        if any(v.get(f) for f in ('new_hard','new_fall','new_jump','protected')):continue
        if any(q['gained']<q['lost'] or q['cross']<q['base_cross']
               for k,q in g.items() if k in {'wood','mat','patch','split','splitR','enter','exit','deep','firm','shear','slick'}):continue
        keep.append(actor)
    return keep

def run(prefix,n):
    # Do not simulate more sectors of failed programs. Pressure first.
    src=confident.source()
    cfg=grid()
    for cohort in ['loads','novel','initial']:
        if not cfg:break
        tag=prefix+'_'+cohort
        if cohort=='initial':legacy.run(tag,src,cfg,n)
        else:
            banks=['bank_novel'] if cohort=='novel' else ['bank_pressure','bank_endurance']
            quick.run(tag,src,cfg,banks,n)
        survivors=summary(tag)
        print('advance',tag,survivors,flush=True)
        cfg={k:cfg[k] for k in survivors}
if __name__=='__main__':run(sys.argv[1],int(sys.argv[2]))
