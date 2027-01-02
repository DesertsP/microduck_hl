from .collect import j,np,out,Path
import ctypes as ct,json,os
root=Path(__file__).parent
seat=Path('brake/freeze')
params=json.loads((seat/'lock.json').read_text())['params']
initial=[1,6,4,.55,1,.15,.5,.7,0,12,.06,0,0,-.7,.4,0,0,.16,0,0,0,0,0,44,12,50,25,0,0,0,0,0,0,0]
def extend(k):
    return list(k)+[0.]*(56-len(k))
def source():
    s=(j.FROZEN/'controller.c').read_text()
    prefix='static const double* F;static const float* regions;static int width; API void configure(const double*k,const float*w,int n){F=k;regions=w;width=n;}\n'
    s=s.replace('static int detect(',prefix+'static int detect(')
    fb=s[s.index('static void feedback_b('):s.index('/* Incremental phase, leg loading')]
    fb=fb.replace('feedback_b','local_flow').replace('region_b','regions').replace('count_b','width')
    s=s.replace('API int candidate(', 'static int soft_walk(')
    i=s.index('static int manage_r(')
    s=s[:i]+fb+(root/'shared.c').read_text()+(root/'step.c').read_text()+(root/'flow.c').read_text()+s[i:]
    pos='    if(test && r[0]==READY_R){'
    s=s.replace(pos,"""    if(test && F[0]>0. && (r[0]==DOWN_R || s[3750])){
        if(!(bits&OPEN_R))return block_r(s,38);
        if(bits&STOP_R)flags&=~ENABLE_RISE;
        if(!s[3753])return rise_flow(p,s,o,u,flags,ready&&moving);
        if((flags&REQUIRED)!=REQUIRED)return block_r(s,2);
        /* Preserve last raw target across the blend, clear obsolete fall latch only. */
        if(s[0]==RECOVERED){
            s[0]=NORMAL;s[8]=0.;s[3200]=s[3201]=1.;
            memcpy(s+3208,s+3754,14*sizeof(double));
            r[0]=RETURN_R;
        }
        if(!ready||!moving)o[48]=o[49]=o[50]=0.;
        if(!ready)r[9]=r[10]=0.;
    }
"""+pos)
    s=s.replace('if(t<44)return APPLIED;', 'if(t<(F[0]<0.?44.:F[23]))return APPLIED;')
    s=s.replace('if(++g[1]<12.)','if(++g[1]<(F[0]<0.?12.:F[24]))')
    s=s.replace('if(g[6]>=50.)','if(g[6]>=(F[0]<0.?50.:F[25]))')
    s=s.replace('s[6]<50||','s[6]<(F[0]<0.?50.:F[25])||')
    s=s.replace('r[7]>=25.', 'r[7]>=(F[0]<0.?25.:F[26])')
    return s
def setup():
    global weights
    body=source()
    if os.environ.get('FUSION_SAMPLE'):
        body=body.replace('static int rise_flow(','''static double*sample;static int rows;
API void record_flow(double*x){sample=x;rows=0;}
static int rise_flow(''').replace('local_flow(x,raw,kk);','if(sample && rows<1200)memcpy(sample+51*rows++,x,sizeof(x));local_flow(x,raw,kk);')
    j.setup_world(body)
    weights=[np.fromfile(out/n,'<f4') for n in ['joint.bin','wide.bin','exact.bin','branch.bin','direct.bin'] if (out/n).exists()]
    j.lab.dll.configure.argtypes=[ct.c_void_p,ct.c_void_p,ct.c_int]
    j.lab.dll.configure.restype=None
def setp(k):
    global mem
    mem=np.array(extend(k),'d')
    w=weights[int(k[27])]
    j.lab.dll.configure(mem.ctypes.data,w.ctypes.data,(len(w)-51)//779)
if __name__=='__main__':
    setup()
    for n in [-1,0,1]:
        k=initial.copy();k[0]=n;setp(k)
        a=[j.trial(job,'test') for job in list(j.schedule(111020000))[:30] if job[0][-1]==1.2]
        print(n,[(r['fall'],r['stable'],r['served'],r['reason']) for r in a[:10]])



