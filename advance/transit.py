"""Blend robust support into travel in proportion to actual commanded motion."""
from .corner import corner_src
from .campaign import *
def transition():
    src=corner_src()
    old='    double gain=h[0]*k[63];'
    assert src.count(old)==1
    # 28..49 are for arc tracking. 50..60 reserved for posture, damping and travel mix.
    src=src.replace(old,old+'''
    const double *w=knob_b+50;
    double speed=hypot(o[48],o[49]);
    double lateral=fabs(o[49])/(speed+.00001);
    double reverse=bound(-o[48]*10.,0.,1.);
    double fast=bound((o[48]-.19)*9.,0.,1.);
    double turn=bound(fabs(o[50])*1.3,0.,1.);
    double forward=(1.-fast)*w[0]+fast*w[1];
    double fore=(1.-reverse)*forward+reverse*w[2];
    double target=(1.-lateral)*fore+lateral*w[3];
    target=(target*(1.-turn)+w[4]*turn)*bound((speed+turn*.1)*9.,0.,1.);
    h[3]+=w[5]*(target-h[3]);
    gain+=h[3]*(1.-bound(gain,0.,1.));''')
    old2='    corner_d(o,s,x,knob_b);'
    return src.replace(old2,'''    if(fabs(o[50])<.1){
        double weight=1.-bound((risk-.08)/.125,0.,1.);
        if(o[48]<-.02){
            x[48]+=weight*knob_b[56]*o[48];
            x[50]+=weight*knob_b[57];
        }else if(o[48]>.02){
            x[48]+=weight*knob_b[58]*o[48];
            x[50]+=weight*knob_b[59];
        }else if(fabs(o[49])>.02){
            x[49]+=weight*knob_b[60]*o[49];
        }
    }
    if(knob_b[35]>.001)corner_d(o,s,x,knob_b);''')
def enable():
    api.source=opt.source=ship.source=transition
def hybrid(tag='rapid48',weights=(.12,.21,.7,.05,0.),rate=.25):
    name,k=trial_cfg(tag)
    k[0]=-5.
    k[50:56]=list(weights)+[rate]
    return name,k
def couple(cfg,turn):
    name,k=cfg[0],cfg[1].copy()
    if turn is not None:k[28:50]=get('corner2',turn)[1][28:50]
    return name,k
def sample(rng,dev,stage,size):
    ids=[i for i,(c,r) in enumerate(dev) if c[1] not in ('turnL','turnR')]
    subset=[dev[i] for i in ids]
    return [ids[i] for i in challenge(rng,subset,stage,size)]
def energy(rows,data):
    v=loss(rows,data)
    a=np.array([(c[-1],r['fall'],r['success']) for (c,b),r in zip(rows,data)])
    return v+.82*a[a[:,0]<=.24,1].mean()+.28*a[a[:,0]<=.44,1].mean()-.027*a[:,2].mean()
def train(workers):
    enable()
    search.generate=sample;search.energy=energy
    bounds={i:(.16,0.,1.) for i in range(50,54)}
    bounds.update({55:(.086,.08,.73),56:(.068,-.2,.22),57:(.074,-.28,.22),58:(.053,-.18,.14),
        59:(.062,-.24,.18),60:(.049,-.13,.22),1:(.012,.068,.18),25:(.014,.057,.16),26:(.019,.8,.97),27:(.057,.72,1.04)})
    evolve('transit',hybrid(),bounds,42,192,12,workers,625814,'qualify/control')
def assemble_mix(cfg,tbl):
    enable()
    k=cfg[1].copy();k[61]=7.
    src=cradle(build((cfg[0],k)),tbl)
    src=small(assisted(update(src,launch()),50),.063,.071,.15,.21)
    assert 'set_b(' not in src and 'load_cradle(' not in src
    return src
def joint_stage(name,cfg,tbl,workers=6):
    src=assemble_mix(cfg,tbl)
    print(name,checks(src),flush=True)
    suite.execute('stage/'+name,stage_cases(),['test'],['full'],workers,src)
    (STORE/'stage'/name/'config.json').write_text(dump([cfg,tbl]))
def verify(workers):
    enable()
    cases=[c for c in stage_cases() if c[1] in TASKS[1:-1] and not c[1].startswith('turn')]
    for it in (10,20,30,41):
        cfg=get('transit',it)
        src=build(cfg)
        tag='travel'+str(it)
        suite.execute(tag,cases,['test'],['full'],workers,src)
        rows=load(STORE/tag)
        print(tag,[sum(r['full_test']['fall'] for c,r in rows if c[-1]==j) for j in [0.]+LEVELS],
          sum(r['full_test']['success'] for c,r in rows if c[-1]),flush=True)
if __name__=='__main__':
    n=int(sys.argv[1])
    train(n)
    verify(n)
