from .performance import *
def rapid_src():
    src=blend_source()
    calm=read_cfg('tr31')[1]
    mark='static const double *adapt_d('
    src=src.replace(mark,'static const double travel_d[64]={'+','.join(map(str,calm))+'};\n'+
        (DIR/'rapid.c').read_text(encoding='utf-8-sig')+'\n'+mark)
    src=src.replace('    if(k[0]>=0.)return k;', '''    if(k[0]>=0.)return k;
    double custom[64];
    if(k[0]<-2.){
        memcpy(custom,travel_d,sizeof(custom));custom[0]=-k[25];
        custom[62]=k[26];custom[63]=k[27];custom[61]=k[61];
        k=custom;
    }''')
    src=src.replace('    feedback_b(x,u,k);','    if(knob_b[0]<-2.)rapid_d(o,s,x,knob_b);\n    feedback_b(x,u,k);')
    assert 'rapid_d(o,s,x,knob_b)' in src
    return src
def enable_rapid():
    api.source=opt.source=ship.source=rapid_src
def zero():
    k=[-3.,.09,.85,.5]+[0.]*60
    k[25:28]=[.135,.94,1.]
    return 's2_3',k
def degrees():
    out={1:(.022,.052,.185),2:(.06,.56,.98),3:(.13,.18,1.12),25:(.017,.065,.214),26:(.021,.79,.99),27:(.09,.54,1.24)}
    for j,sigma in enumerate([.108,.48,.108,.48,.009,.047,.009,.047,.22,.021,.09,.021,.09,.38,.46,.066,.087,.047,.085,.096,.096],4):
        out[j]=(sigma,-3.*sigma,3.*sigma)
    return out
def run(name='rapid1',iterations=64):
    enable_rapid()
    search.energy=loss
    search.generate=challenge
    evolve(name,zero(),degrees(),iterations,176,14,4,111708,'mixed')
    race(name+'eval',[get(name,i) for i in (8,16,24,32,40,48,56,63)]+[zero()],[0.]+LEVELS,4)
    print(rank(name+'eval'),flush=True)
if __name__=='__main__':run()
