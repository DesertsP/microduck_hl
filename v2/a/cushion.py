"""A37. Symmetric damping of excessive differential leg swing.
A lower gain is used for swing yaw. Sensor units are radians and rad/s.
No hidden simulator time, surface, delay or contact flag enters the law.
"""
from .pivot import *
from .audit import pool, panelsets

def cushion(beta,blob=None):
    s=pivot(beta,blob)
    s=s.replace("if(danger)a[28]=k[6]+1.;","""
    if(tr[3]<.02 && fabs(o[3])<.07)a[246]=0.;
    if(danger==1 && !a[20]){
        double cross=sqrt(o[0]*o[0]+o[2]*o[2]);
        if(cross>k[6] || omega>k[5])a[246]=1.;
        if(a[246])danger=0;
    }
    if(danger==2 && (omega>.77 || fabs(o[2])>2.))danger=0;
    if(danger){
        if(a[28]<=0.)a[245]=danger;
        a[28]=401.;
    }""")
    s=s.replace("a[0]*=1.-k[5];","a[0]*=.82;")
    s=s.replace("double change=a[0]*k[2]*clip1(proposal-u[i],k[3]);","""
        double authority=a[245]==2.?.18:k[3];
        double change=a[0]*clip1(proposal-u[i],authority);
        if(i<5 || i>=9){
            int j=i>=9?i-9:i;
            double spread=o[6+j]+o[15+j];
            double rate=o[20+j]+o[29+j];
            double w=fabs(o[2])*.40+fabs(o[0])*.20;
            double scale=(w-.32)*1.6;
            if(scale<0.)scale=0.;
            if(scale>1.)scale=1.;
            double adjust=k[2]*rate+k[4]*spread;
            double limit=j<2?.027:.060;
            change-=a[0]*scale*clip1(adjust,limit);
        }""")
    s=s.replace("clip1(change-a[1+i],k[4])","clip1(change-a[1+i],authority)")
    assert "double authority" in s
    return s

def bank():
    return {f'w{i:02}':[.29,.062,damp,authority,spring,9.,9.,10.,.117,.72,h,.060]
        for i,(damp,spring,authority,h) in enumerate(itertools.product(
            (0.,.0025,.005,.009), (0.,.04,.08), (.14,.18), (.55,.8)))}

def challenge():
    """Largest adverse episodes for action research; no denominator inferred."""
    groups=panelsets(27)+[("a35","x03"),("a36","x05")]
    cases={};std=[]
    for name,ref in groups:
        assert (OUT/name/"complete.json").exists()
        r=rows() if ref=="train" else list(read(ref))
        base={key(q):q for q in r}
        b=data(name)["h01" if name.startswith('a2') else 'f00']
        for k,v in b.items():
            if not v['trigger']:continue
            a=base[k]
            if set(v['hard'])-set(a['hard']) or (v['slip_mm']>46. and 'slide' not in a['hard']) or (not v['fall'] and v['tilt']>20):
                cases[k]=a
            if a['fall'] and v['success'] and k[2]=="mat":std.append(a)
    # Keep stable recoveries to penalize over-damping.
    rng=np.random.default_rng(443)
    for j in rng.choice(len(std),size=min(22,len(std)),replace=False):
        cases[key(std[j])]=std[j]
    return cases

def stress(name,subset=None):
    d=challenge() if subset is None else subset
    b=fixed()
    cfg=bank()
    run(name,dict(code=None,**cfg),list(d),cushion(b),initializer=init_panel,extra={'data_sha':sha(gate_data()),'beta':b.tolist()})
    for k,r in data(name)["code"].items():assert r['trajectory']==d[k]['trajectory'],k
    summarize(name)
if __name__=="__main__":stress(sys.argv[1])

