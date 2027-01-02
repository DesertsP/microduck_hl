"""Case-level temporal diagnostics and bounded hand-back alternatives."""
from . import arena as A,stress as P,panel
from .arena import *
def augmented():
    src=P.combined()
    before='if(age>(int)k[7])return rc;'
    assert src.count(before)==1
    src=src.replace(before,'''
    /* A four-sample quiet interval alone shouldn't release into a developing
       overturn. Pause the fade and briefly restore gain if motion returns. */
    double duration=k[7];
    double slack=duration-age;
    double speed=sqrt(o[0]*o[0]+o[1]*o[1]);
    if(k[15]>0.){
        if(!a[5]&&age>=duration-k[8]){
            int quiet=tilt<k[16]&&speed<k[17]&&knee<.40;
            a[3]=quiet?a[3]+1.:0.;
            if(a[3]>=k[18])a[5]=1.;
            if(!a[5]&&a[4]<k[15])a[4]+=1.;
        }
        slack+=a[4];
        if(k[19]>0. && slack<0. && j<183 && risk>threshold*k[19] && slope>k[5] && !a[6]){
            a[6]=1.;a[0]=j+1;a[3]=a[4]=a[5]=0.;age=0;slack=duration;
            a[30+17]=0.;
        }
    }
    if(slack<0.)return rc;
    ''').replace('bound((k[7]-age)/k[8]','bound(slack/k[8]')
    return src
def logger(src):
    start='    int j=t-100;\n    double *a=s+1750;'
    assert start in src
    return src.replace(start,start+'''
    record_state(j,a,o,u);
    ''').replace('static int student(','''
static double events[200][12];
API const double* download(void){return &events[0][0];}
API void empty_events(void){memset(events,0,sizeof(events));}
static void record_state(int j,double*a,const double*o,const double*u){
    double *v=events[j];v[0]=1.;v[1]=a[0];v[2]=o[3];v[3]=o[1];
    v[4]=o[4];v[5]=o[0];v[6]=.5*(o[9]-o[18]);
    v[7]=a[3];v[8]=a[4];v[9]=a[5];v[10]=a[6];v[11]=a[30+17];
}
static int student(''')
def inspect(tag,n,keys,opts):
    src=logger(augmented())
    dst=TMP/tag;dst.mkdir(exist_ok=False)
    panel.configure('original',src,opts)
    A.obj.bridge.download.restype=ct.POINTER(ct.c_double)
    A.obj.bridge.empty_events.restype=None
    allrows=[]
    traces=[]
    for k,g in keys:
        out={}
        for a in BASES+list(opts):
            A.obj.bridge.empty_events()
            out[a]=A.run(k,a)
            if a in g:assert out[a]['hash']==g[a]['hash']
            if a in opts:
                data=np.ctypeslib.as_array(A.obj.bridge.download(),(200,12)).copy()
                at=np.flatnonzero(data[:,1])
                if len(at):
                    j=int(at[0]-1)
                    out[a]['start']=j
                    out[a]['swaps']=int(data[:,11].max())
                    out[a]['rearm']=int(data[:,10].max())
                    out[a]['extension']=int(data[:,8].max())
                traces.append(data)
        allrows.append([k,out])
    with gzip.open(dst/'stats.gz','xt') as f:json.dump(allrows[0],f);[f.write('\n'+json.dumps(r)) for r in allrows[1:]]
    (dst/'plan.json').write_text(json.dumps(dict(model=MODEL,options=opts,source=sha(src),keys=[z[0] for z in allrows])))
    np.savez_compressed(dst/'events.npz',events=np.stack(traces))
    (dst/'end.json').write_text(json.dumps(dict(n=len(keys),sha=fingerprint(dst/'stats.gz'))))
if __name__=='__main__':
    rows=read('capture02')
    keys=[(k,g) for k,g in rows if g['2_32']['fall'] and not g['joint']['fall']]
    par=P.knobs()['2_32'][0]
    opts={n:(par+k,None) for n,k in [('2_32',[0]*5),('settle',[70,.06,.4,10,0]),('retry',[1,.06,.4,10,1.]),
             ('both',[110,.05,.26,20,1.]),('long',[130,.015,.09,18,0])]}
    inspect('late01',0,keys,opts)
