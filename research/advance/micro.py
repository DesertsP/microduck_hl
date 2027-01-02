from .fine import *
def small(src,cut=.067,exit=.092,target=.15,tilt=.21):
    src=precision(src,tilt)
    src=src.replace('demand<.14 && balance<.105',f'demand<{cut} && balance<.105')
    src=src.replace('demand<.205 && s[0]==NORMAL',f'demand<{exit} && s[0]==NORMAL')
    # Lift commands below the empirically observed walk-onset dead zone.
    # Continuous ramp, zero command never creates a step.
    key='    double b=bound((risk-.06)/.16,0.,1.);'
    assert src.count(key)==1
    return src.replace(key,'''    if(o[48]<-.02 && o[48]>-TARGET && !s[3606]){
        double z=bound((-o[48]-.02)/.047,0.,1.);
        x[48]*=1.+z*(TARGET/(-o[48])-1.);
    }
'''.replace('TARGET',str(target))+key)
def microstudy():
    enable_mix();regress.OUT=STORE
    base=assisted(update(build(options()[1]),launch()))
    for i,(cut,out,target) in enumerate([(.067,.092,.15),(.067,.18,.15),(.091,.125,.15),(.067,.091,.135),(.063,.071,.15)]):
        src=small(base,cut,out,target)
        checks(src)
        regress.regression('micro'+str(i),src,91283000,10,2)
if __name__=='__main__':microstudy()
