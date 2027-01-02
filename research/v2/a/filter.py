"""Offline selective intervention analysis. No physical evaluations generated here.
Reject a trigger by retaining q09 output for the entire command. The final
causal guard must always be rerun in closed loop on unfiltered machines."""
from .diagnose import *
def features(o,i,t):
    x=o[i,t]
    h=o[i,t-9:t+1]
    return dict(p=-x[3],r=abs(x[4]),s=-x[1],s0=-h[-3:,1].mean(),v=float(x[48]),
      avg=-h[:,3].mean(),history=-o[i,t-19:t+1,3].mean(),
      maxroll=np.max(abs(h[:,4])),sway=np.max(abs(h[:,0])),yaw=np.mean(h[:,2]),
      delta=np.linalg.norm(x[6:20]-x[34:48]),speed=np.linalg.norm(x[20:34]),
      pitchfloor=-h[:,3].max(),phase=abs(x[9]+x[18]),past=float(x[5]),
      hips=abs(x[8]+x[17]),knee=x[9]-x[18],energy=np.sum(h[:,0]**2+h[:,1]**2),
      vibration=np.max(abs(np.diff(h[:,1]))))
def evaluate(name,ref):
    r,o=all_records(ref);idx={key(x):i for i,x in enumerate(r)}
    A={key(x):x for x in r};d=data(name);out={}
    for n,b in d.items():
        vals={}
        for k,y in b.items():
            if y['first_trigger']<0:continue
            i=idx[k];t=y['first_trigger']
            if t<20:continue
            z=features(o,i,t);vals[k]=z
        out[n]=vals
    return A,d,out

def analysis(name,ref,version):
    a,d,out=evaluate(name,ref);b=d[version];z=out[version]
    stats=Counter()
    print(name,version)
    for h in [0.,.02,.035,.045,.055,.065,.075]:
        for angle in [.11,.135]:
            poses={k:b[k] for k,v in z.items() if v["avg"]>=h and v["p"]<angle and v["s"]<1.2 and v["r"]<.117}
            print(h,angle,len(poses),scan(a,poses))
    for k,v in z.items():
        x=a[k];y=b[k]
        if set(y['hard'])-set(x['hard']) or x['success'] and not y['success']:
            stats[k[2]]+=1
            if k[2]=='mat' or set(y['hard'])-set(x['hard']) or k[2] in ('exit','split','splitR'):
                print(k[:3],y['hard'] or y['errors'],*[round(float(v[w]),3) for w in ('p','r','s','avg','history','speed','vibration')])

if __name__=="__main__":
    analysis(*sys.argv[1:])

