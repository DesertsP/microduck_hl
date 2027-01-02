"""Read-only observer around exported DLL. Reuse verified five-arm rows."""
from .arena import *
from . import final as J,arena as A,delivery as E,panel as D
observe="""
static double audit_capture[10];
API const double *capture_info(void){return audit_capture;}
API void clear_capture(void){memset(audit_capture,0,sizeof(audit_capture));}
"""
body="""
    int t=s[900]?(int)s[901]:-50;
    int rc=tested_action(p,s,o,u,flags,slot);
    if(t>=100 && !rc){
        if(s[1750] && !audit_capture[0]){
            audit_capture[0]=s[1750];
            audit_capture[1]=o[3];audit_capture[2]=o[1];
            audit_capture[3]=o[4];audit_capture[4]=o[0];
            audit_capture[5]=s[1751];
        }
        audit_capture[6]=s[1754];audit_capture[7]=s[1755];
        audit_capture[8]=s[1797];
        for(int j=0;j<14;j++)audit_capture[9]=fmax(audit_capture[9],fabs(u[j]-o[34+j]));
    }
    return rc;
"""
def setup():
    with patch.object(J,'EXT',observe+J.EXT.replace('return tested_action(p,s,o,u,flags,slot);',body)):
        J.setup('original',None)
    A.obj.bridge.capture_info.restype=ct.POINTER(ct.c_double)
    A.obj.bridge.clear_capture.restype=None
def one(item):
    label,k,target=item
    D.P.push=(150+k[1]+k[7],k[8]) if len(k)>7 else None
    A.obj.bridge.clear_capture()
    r=A.run(k[:7],'student')
    assert r['hash']==target,(label,k)
    z=np.ctypeslib.as_array(A.obj.bridge.capture_info(),(10,)).copy()
    return [label,k],dict(trigger=int(z[0])-1 if z[0] else None,
        sensors=z[1:5].round(6).tolist(),direction=int(z[5]),grace=int(z[6]),quiet=bool(z[7]),
        switches=int(z[8]),jump=round(float(z[9]),7),hash=target)
def tasks():
    for label in ['original','push']:
        for k,g in read('final01'+label):
            yield label,k,g['student']['hash']
def run(n):
    if not n:
        import itertools
        setup()
        for q in itertools.islice(tasks(),48):one(q)
        print('48 exact')
        return
    work=list(tasks());d=TMP/'activation01';d.mkdir(exist_ok=False)
    (d/'plan.json').write_text(json.dumps(dict(parents={v:fingerprint(TMP/('final01'+v)/'stats.gz') for v in ['original','push']},
        model=MODEL,hz=50,scale=1,filter=[.5,.7],script=fingerprint(__file__),source=sha(E.payload()))))
    with ProcessPoolExecutor(n,initializer=setup) as pool,gzip.open(d/'stats.gz','xt') as f:
        for i,row in enumerate(pool.map(one,work,chunksize=5),1):
            f.write(json.dumps(row)+'\n')
            if i%2000==0:print(i,flush=True)
    assert i==15360
    (d/'end.json').write_text(json.dumps(dict(n=i,sha=fingerprint(d/'stats.gz'))))
if __name__=='__main__':run(int(sys.argv[1]))
