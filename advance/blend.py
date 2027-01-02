from .qualify import *
def blend_source():
    src=shielded()
    k=get('integrate',61)[1]
    assert k[1]==8 and get('integrate',61)[0]=='s2_3'
    decl='static const double urgent_d[64]={'+','.join(map(str,k))+'};\n'
    code=(DIR/'blend.c').read_text(encoding='utf-8-sig')
    mark='API int candidate('
    assert src.count(mark)==1
    src=src.replace(mark,decl+code+'\n'+mark)
    key='    const double*k=knob_b;'
    assert src.count(key)==1
    return src.replace(key,'    double gains_d[64];const double*k=adapt_d(o,s,gains_d);')
def enable_mix():
    api.source=opt.source=ship.source=blend_source
def mix(tag,threshold,decay,amount=1.):
    name,k=read_cfg(tag)
    assert name=='s2_3' and k[1]==8
    k[0]=-threshold;k[62]=decay;k[63]=amount
    return name,k
def options():
    return [mix(tag,*params) for tag in ['tr31','mt40','mir31','ms40'] for params in [
        (.105,.89),(.14,.95),(.18,.94),(.105,.95,.55),(.17,.97,.72)]]
def probe():
    enable_mix()
    race('blend',options(),[0.]+LEVELS,5)
    print(rank('blend'),flush=True)
if __name__=='__main__':probe()
