"""A52. Short feedback pulse vs continued takeover on the downward pitch arc.
The admission test has no access to future tilt or controller outcome.
"""
from .dual import *

def subset():
    out={};stable=[];rescued=[]
    for name,tag in [('a44','z00'),('a45','i01')]:
        d=data(name);base=d["code"]
        for k,v in d[tag].items():
            if not v['trigger']:continue
            a=base[k]
            if set(v["hard"])-set(a["hard"]) or (a["success"] and not v["success"]):
                out[k]=a
            elif name=='a45' and a["fall"] and not v["fall"]:rescued.append(a)
            elif name=='a45' and a["success"] and v["success"]:stable.append(a)
    rng=np.random.default_rng(224)
    for group,n in ((rescued,35),(stable,8)):
        if group:
            for j in rng.choice(len(group),size=min(n,len(group)),replace=False):
                out[key(group[j])]=group[j]
    return out

def pulse(beta,blob):
    s=generate(beta,blob)
    a=s.index("            if(!a[246]")
    b=s.index("            if(!a[247]",a)
    s=s[:a]+s[b:]
    s=s.replace("if(accepted)a[28]=1.;","""
        if(accepted){a[28]=1.;a[252]=0.;}
        if(a[28]>0.){
            a[252]+=1.;
            if(a[252]>k[0])a[28]=0.;
        }""")
    s=s.replace("else a[0]*=.82;", "else a[0]*=k[2];")
    s=s.replace("double change=a[0]*clip1(proposal-u[i],k[3]);","""
        int j=i>=9?i-9:i;
        double strength=1.;
        if(k[4]==1. && (j<2 || j>4))strength=.45;
        if(k[4]==2. && (j<2 || j>3))strength=.32;
        double change=a[0]*strength*clip1(proposal-u[i],k[3]);""")
    return s

def settings():
    return {f'u{i:02}':[duration,.41,.75,lim,axis,.085,.24,9.,.067,.72,1.9,.145]
        for i,(duration,lim,axis) in enumerate(itertools.product(
             (5.,10.,20.,36.,100.),(.12,.18,.26),(0.,1.,2.)))}

if __name__=="__main__":
    b=load_fit()
    routine(sys.argv[1],REFS,settings(),b,pulse(b,gate_data()),cases=subset())

