"""Screen for stable changes to the stance feedback on preselected dev cases."""
from .explore import batch, triggered, knobs

def settings():
    out=dict(code=None)
    def put(name,**kw):
        out[name]=knobs(**dict(dict(threshold=.103,lead=.04,release=.045),**kw))
    for g in [-.05,-.022,.022,.05]:
        put(f"rate{g}",gyro=g)
    for g in [-.65,.65]:
        put(f"hip{g}",hip=g)
        put(f"ankle{g}",ankle=g)
        put(f"knee{g}",knee=g)
        put(f"legs{g}",hip=g,ankle=-g)
    for g in [-.07,.07]:
        put(f"lift{g}",lift=g)
    for g in [.15,.3]:
        put(f"stride{g}",stride=g)
    for g in [-.2,.25]:
        put(f"ema{g}",ema=g)
    put("active",stride=.2,ankle=.38,hip=.18,knee=.2,lift=-.045,gyro=.012)
    put("damp",stride=.22,ankle=.2,hip=-.32,knee=.12,lift=.045,gyro=-.02)
    return out

if __name__=="__main__":
    batch("refine01",triggered(),settings(),10)

