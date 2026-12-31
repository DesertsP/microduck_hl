"""Avoid passing floating-point expressions through the local Win64 TCC ABI.
All clamp operands in this controller are pure and free of side effects."""
import re
from . import frozen

def source(text, turn=0):
    if turn:
        from . import reversal
        text = reversal.inject(text)
    for name, expression in [
        ("bound", "(x,a,b) ((x)<(a)?(a):((x)>(b)?(b):(x)))"),
        ("clip1", "(x,a) ((x)>(a)?(a):((x)< -(a)? -(a):(x)))"),
        ("dead", "(x,a) ((x)>(a)?(x)-(a):((x)< -(a)?(x)+(a):0.))"),
    ]:
        pat = r"(?m)^static double "+name+r"\(.*$"
        text, n = re.subn(pat, "#define "+name+expression, text)
        assert n==1
    return text


def save(key,spec,root=None):
    from . import reversal
    turn=spec.get("reversal",0)
    base_source=frozen.source
    base_assemble=frozen.assemble

    def build(*args,**kwargs):
        text=source(base_source(*args,**kwargs),turn)
        if spec.get("braking",0)>=42:
            tag="                    if(mode>=24){"
            assert text.count(tag)==1
            text=text.replace(tag,"""
                    if(mode>=42){
                        /* Intervene when lean projected from body rate predicts
                           excursion. Never sample injected latencies or contacts. */
                        double h=mode==43?.062:(mode==44?.090:.075);
                        double margin=mode==45?.018:(mode==46?.030:.024);
                        double future=fabs(o[3]+h*o[1]);
                        double v=(future-margin)*24.;
                        weight=bound(v,0.,1.);
                        if(mode==47)weight=.12+.88*weight;
                        if(mode==48 && t>2.)weight*=.78;
                    }else if(mode>=24){""")
        return text

    def parameters(reversal=0,portable=True,**params):
        p=base_assemble(**params)
        assert portable is True
        if turn:
            i=int(p[1])+58
            assert not p[i:i+6].any()
            p[i:i+6]=settings
        return p

    settings=reversal.settings()[turn]
    frozen.source=build
    frozen.assemble=parameters
    try:
        return frozen.save(key,dict(spec,portable=True),root)
    finally:
        frozen.source=base_source
        frozen.assemble=base_assemble
