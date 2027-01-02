"""Preserve the more stable rectilinear gait and recruit the faster regulator for curves."""
from .transit import *
def unified():
    src=transition()
    key='    double gains_d[64];const double*k=adapt_d(o,s,gains_d);'
    assert src.count(key)==1
    src=src.replace(key,key+'''
    /* Blend by commanded curvature and lateral fraction only. Do not
       select a policy by event time or externally supplied severity. */
    double lateral_d=fabs(o[49])/(.0001+hypot(o[48],o[49]));
    double turn_d=bound((fabs(o[50])-.1)*1.8,0.,1.);
    double desired_d=bound(lateral_d*1.1+turn_d,0.,1.);
    double *mix_d=s+3129;
    double alpha_d=desired_d>*mix_d?.62:.23;
    *mix_d+=alpha_d*(desired_d-*mix_d);
    double blend_d=bound(*mix_d,0.,1.);
    if(blend_d==0.){
        for(int j=2;j<=60;j++)gains_d[j]=urgent_d[j];
    }else{
        for(int j=2;j<=60;j++)gains_d[j]+=(1.-blend_d)*(urgent_d[j]-gains_d[j]);
    }
    ''')
    return src.replace('double r=response*dir;','double r=response*dir*s[3129];')
def config_unified(tag):
    name,k=couple(hybrid('rapid24',(0.,0.,0.,.01,0.)),15)
    k[39:50]=get('corner2',39)[1][39:50]
    if tag=='unity2':
        k[60]=get('transit',30)[1][60]
    return name,k
def run(tag,workers):
    api.source=opt.source=ship.source=unified
    name,k=config_unified(tag)
    k[61]=7.
    tbl=table('cradle1')
    src=cradle(build((name,k)),tbl)
    src=small(assisted(update(src,launch()),50),.063,.071,.15,.21)
    print(tag,checks(src),flush=True)
    suite.execute('stage/'+tag,stage_cases(),['test'],['full'],workers,src)
    (STORE/'stage'/tag/'config.json').write_text(dump([[name,k],tbl]))
def verify_linear(tag):
    pred={}
    for name in ['i61',tag]:
        rows=load(STORE/'stage'/name)
        h={tuple(c):r['full_test']['hash'] for c,r in rows if c[1] in ('walk','back','fast','stand','stop')}
        if pred:assert pred==h
        pred=h
    print(tag,'rectilinear, stand and stop hashes matched',len(pred))
if __name__=='__main__':
    run(sys.argv[1],int(sys.argv[2]))
    verify_linear(sys.argv[1])
