"""Supplemental walk substitution and timing sensitivity summaries."""
from .review import *
def cols(k):
    if len(k)==11:
        if k[8]==0:return 'quiet'
        return 'front' if k[8]>0 else 'rear'
    return part(k)
def split(tag):
    rows=read(tag)
    if tag.startswith('factor'):
        labels=['quiet','front','rear']
    elif tag.startswith('compat_long'):labels=['short','long']
    else:labels=['front','rear','reg','stress']
    def label(k):
        if tag.startswith('compat_long'):return 'short'if k[7]==3 else 'long'
        return cols(k)
    result={}
    for l in labels:
        r=[(k,g)for k,g in rows if label(k)==l]
        metrics=dict(n=len(r),actors={},pairs={})
        for n in r[0][1]:
            v=[g[n]for k,g in r]
            metrics['actors'][n]=[sum(x['fall']for x in v),sum(x['done']for x in v),sum(x['refused']for x in v),sum('limit'in x['hard']for x in v)]
            if n.endswith('_advance')or n=='locked':
                base=n.removesuffix('_advance')if n.endswith('_advance')else 'student'
                metrics['pairs'][n]=[sum(bool(g[base]['fall'])and not g[n]['fall']for k,g in r),
                    sum(not g[base]['fall']and bool(g[n]['fall'])for k,g in r),
                    sum(not g[base]['hard']and bool(g[n]['hard'])for k,g in r),
                    sum(g[base]['done']and not g[n]['done']for k,g in r)]
        if tag.startswith('factor'):
            metrics['delays']={}
            for lag in [3,6]:
                for imu in [0,1]:
                    a=[g for k,g in r if k[9:]==[lag,imu]]
                    metrics['delays'][str((lag*5,imu*20))]=[len(a)]+[sum(g[n]['fall']for g in a)for n in ('onnx','teacher_joint','student','locked')]
        result[l]=metrics
        print(tag,l,len(r),[(n,a[:2])for n,a in metrics['actors'].items()if n not in ['q12','joint']],metrics['pairs'].get('locked_advance',metrics['pairs']['locked']),flush=True)
    with (ROOT.parents[1]/'brake'/(tag+'.json')).open('x')as f:json.dump(result,f,indent=1)
if __name__=='__main__':
    for tag in sys.argv[1:]:split(tag)
