from .combo import *
def shape():
    return render().replace('double risk=-pitch-gains[4]*clip1(rate,1.8)-gains[3];','''double risk=-pitch-gains[4]*clip1(rate,1.8)-gains[3];
        // Past peak measured lean is a stronger gate than a single noisy gyro sample.
        if(pitch < -gains[5] && j<=38)s[959]=1.;
        if(!s[959])risk=0.;''')
def selected():
    p,rows=read('combined')
    return [tuple(k) for i,(k,g) in enumerate(rows) if any(a['fall'] for a in g.values()) or i%21==0]
if __name__=='__main__':
    cfg={'stock':[0]*6,'parent':[0,0,0,0,0,1]}
    for i,(f,th) in enumerate([(.8,.098),(1,.104),(.55,.09)]):
        for j,(g,entry,lead) in enumerate([(1.4,.06,.09),(1,.068,.09),(1.6,.075,.06),(1,.055,.04)]):
            cfg[f't{i}{j}']=[f,g,th,.034,lead,entry]
    launch('tight3',selected(),cfg,shape(),9,'unified')
