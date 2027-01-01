from .fusion import *
from .gains import render
def strategy():
    src=fused()
    header=render('early').replace('static void emergency(', 'static void residual_r(')+cfile('stride')
    src=src.replace('static int step_r(',header+'\nstatic int step_r(')
    src=src.replace('int rc=adaptive(p,s,o,u);','''double mapped_r[61];memcpy(mapped_r,o,sizeof(mapped_r));
    for(int i=48;i<51;i++)mapped_r[i]*=1.-s[3324];
    int rc=adaptive(p,s,mapped_r,u);''')
    src=src.replace('    history_r(o,a+32,x);','''    track_r(a,o);
    history_r(o,a+32,x);''')
    src=src.replace('a[2]=k[3];a[3]=0.;','a[2]=k[3];a[3]=0.;a[17]=0.;')
    src=src.replace('    if(a[2]<=0.)return rc;','''    double request=0.;
    if(a[2]>0. && !idle)request=k[32]*bound((level-.06)*5.,0.,1.);
    a[24]+=bound(request-a[24],-.045,.24);
    if(a[2]<=0.){
        /* Dead band preserves G37 on ordinary low-risk strides. */
        if(!idle && m>1. && vote>k[34] && level>.16 && k[33]>0.){
            double trim[14];memcpy(trim,u,sizeof(trim));
            stride_r(a,o,trim,k);
            for(int i=0;i<14;i++){
                double r=u[i]+k[33]*clip1(trim[i]-u[i],.095);
                u[i]=o[34+i]+clip1(r-o[34+i],.39);
            }
            s[3525]++;
            if(allocate(u))return lockout(s,10);
            inside(s,u,1.);
        }
        return rc;
    }''')
    src=src.replace('obs[i]*=(a[11]==2.?0.:k[5]);','obs[i]*=(a[11]==2.?0.:k[5])*(1.-a[24]);')
    src=src.replace('    emergency(obs,v);','''    emergency(obs,v);
    if(!idle){
        stride_r(a,obs,v,k);
        if(a[17]<3. && level>.14 && a[3]<65. && a[2]<=12.)a[2]+=k[35];
    }''')
    return src.split('static const double gains_r[64]')[0]+"""
static double params_r[64];
API void configure_r(const double*k){memcpy(params_r,k,sizeof(params_r));}
API int candidate(const double*p,double*s,const double*o,double*u){return save_r(p,s,o,u,params_r);}
"""
def gains(**args):
    g=FORECAST+[0.]*12
    keys=['sag','other','head','reach','cross','flex','pitch','roll','slow','trim','vote','extra']
    for k,v in args.items():g[24+keys.index(k)]=v
    return g
def sweep():
    opts=[gains(),gains(sag=.8),gains(sag=1.,other=1.,head=1.),gains(sag=.8,other=.8)]
    for name,values in [('reach',[-.16,.16]),('cross',[-.14,.14]),('flex',[-.14,.14]),('pitch',[-.16,.16]),
                        ('roll',[-.14,.14]),('slow',[.45,.88]),('extra',[1.])]:
        for val in values:opts.append(gains(**{name:val}))
    rows=read('precheck')
    eligible=[(c,a['full_base'],c[3]-1) for c,a in rows if c[1] not in ('stand','stop') and c[-1] and a['full_base']['fall'] and a['full_test']['trigger'] and a['full_base']['at']>c[3] and a['full_base']['at']-c[3]<60]
    rng=np.random.default_rng(17)
    chosen=[eligible[i] for i in rng.permutation(len(eligible))[:1500]]
    run('stride',strategy(),chosen,opts,opts[0],114,9)
if __name__=='__main__':sweep()

