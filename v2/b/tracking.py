"""Development-only tracking history. Evaluate before the first intervention.
All regressors are available to C. No scene metadata enter an estimator.
Construction of retrospective slices uses recorded scores only after probing.
"""
from .summary import rows_of,HERE
from .transfer import OUT,key,digest,load,np
from .archive import create
from v2 import check
import json,sys
IND=np.array([0,1,2,3,4,9,10,11,12,13])
def signals(label):
    d,src,rows=rows_of(label)
    if d.get('pressure'):
        mm=np.memmap(OUT.parent/d['baseline']/'obs.bin',dtype='<f4',mode='r').reshape(-1,75)
        def sensors(a):
            m=mm[a['offset']:a['offset']+a['calls']]
            assert digest(m.tobytes())==a['obs_sha']
            return m[:,:51]
    else:
        rr,O,_=load(d['baseline'])
        ids={key(r):i for i,r in enumerate(rr)}
        def sensors(a):return O[ids[key(a)]]
    for r in rows:
        if r['first_trigger']<0:continue
        a=src[key(r)]
        yield a,r,np.ascontiguousarray(sensors(a)[:r['first_trigger']+1],dtype=float)

def probe(o):
    e=o[:,34+IND]-o[:,6+IND]
    v=o[:,20+IND]
    ed=np.diff(e,axis=0,prepend=e[:1])
    d=np.diff(o[:,34+IND],axis=0,prepend=o[:1,34+IND])
    a=np.diff(v,axis=0,prepend=v[:1])
    vel=(v*v).sum(1)
    err=(e*e).sum(1)
    norm=(d*d).sum(1)
    acc=(a*a).sum(1)
    def dot(x,y):return (x*y).sum(1)
    alpha=.05
    w=alpha*(1-alpha)**np.arange(len(o))[::-1]
    m=lambda f:float(w@f)
    tt=m(vel)+.5
    rr=m(err)+.01
    dd=m(norm)+.002
    av=m(acc)+1.
    return dict(tv=m(dot(e,v))/tt,te=m(dot(e,v))/np.sqrt(tt*rr),ev=np.sqrt(rr/tt),
           e=np.sqrt(rr),v=np.sqrt(tt),a=np.sqrt(av),d=np.sqrt(dd),ea=m(dot(e,a))/np.sqrt(av*rr),
           ed=np.sqrt(m(dot(ed,ed))),edn=np.sqrt(m(dot(ed,ed))/rr),da=m(dot(d,a))/np.sqrt(dd*av),
           dv=m(dot(d,v))/np.sqrt(dd*tt),de=m(dot(d,e))/np.sqrt(dd*rr),de1=m(dot(d,e))/dd,
           em=m(np.sqrt(err)),wa=m(abs(o[:,1])),wy=m(abs(o[:,2])),wr=m(abs(o[:,0])),
           current=abs(o[-1,1]),vx=o[-1,48])
def gather(name):
    csv=[]
    manifest=json.loads((HERE/'evidence'/(name+'.json')).read_bytes())
    for label in manifest['cohorts']:
        for a,r,o in signals(label):
            if r['actor']!=manifest['actor']:continue
            q=check.pair(a,r)
            csv.append(dict(case=key(a),group=label,lag=a['lag'],imu=a['imu'],tilt=a['tilt'],
              saved=q['rescued'],gain=q['gained'],src=q['base_pass'],loss=q['lost'],flag=q['new_hard'],**probe(o)))
    create(OUT/(name+'-tracking-v2.json'),json.dumps(csv,allow_nan=False).encode())
    return csv
def read(name):
    x=json.loads((OUT/(name+'-tracking-v2.json')).read_bytes())
    return {k:np.asarray([r[k] for r in x]) for k in x[0]}
def report(name):
    if not (OUT/(name+'-tracking-v2.json')).is_file():gather(name)
    x=read(name)
    f=x['vx']>.05
    for label in ['lag','imu','tilt','src','gain','saved','loss']:
        if label=='lag' or label=='imu':
            for val in np.unique(x[label]):
                i=f&(x[label]==val)
                print(label,val,i.sum(),*(x[z][i].sum() for z in ('saved','src','loss')))
    for h in list(x)[10:]:
        print(h,*[' '.join('%.4f'%v for v in np.quantile(x[h][f&m],[.1,.5,.9])) for m in (x['lag']<=20,x['lag']==30,x['src']>0,x['saved']>0,x['loss']>0)])
if __name__=='__main__':report(sys.argv[1])
